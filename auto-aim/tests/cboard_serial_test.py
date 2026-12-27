"""MasterMachine v2 USB integration test using a Linux PTY, without hardware."""
import os
import pty
import select
import struct
import subprocess
import sys
import tempfile
import time
import tty


def reject_config(probe, setting, message):
    with tempfile.NamedTemporaryFile(mode="w", suffix=".yaml") as config:
        config.write("serial_port: /dev/null\n" + setting + "\n")
        config.flush()
        result = subprocess.run([probe, config.name], capture_output=True, text=True, timeout=3)
        assert result.returncode != 0 and message in result.stderr, result


def run_case(probe, explicit_protocol):
    master, slave = pty.openpty()
    process = None
    try:
        tty.setraw(slave)
        with tempfile.NamedTemporaryFile(mode="w", suffix=".yaml") as config:
            config.write(
                f"serial_port: {os.ttyname(slave)}\n"
                "baudrate: 115200\nserial_timeout_ms: 500\nmax_imu_age_ms: 100\n"
            )
            if explicit_protocol:
                config.write("serial_protocol: master_machine_v2\n")
            config.flush()
            process = subprocess.Popen(
                [probe, config.name, "--states"], stdout=subprocess.PIPE, stderr=subprocess.STDOUT
            )
            imu = master_frame(2, struct.pack("<6f", 0.25, -0.5, 0.125, 1, 2, 3))
            motion = master_frame(8, struct.pack("<3f", 1, 2, 3))
            joint = master_frame(12, struct.pack("<2f", -0.5, 0.25))
            # Only a valid, finite 34-byte IMU frame may update the attitude.
            bad_header = imu[:3] + bytes([imu[3] ^ 1]) + imu[4:-2]
            bad_header += struct.pack("<H", master_crc16(bad_header))
            invalid = (
                b"noise" + bad_header + imu[:-1] + bytes([imu[-1] ^ 1])
                + master_frame(2, struct.pack("<6f", 0, 0, 0, 0, 0, float("nan")))
                + master_frame(2, bytes(20)) + master_frame(8, bytes(24)) + motion + joint
            )
            time.sleep(0.05)
            for _ in range(10):
                os.write(master, invalid)
                time.sleep(0.005)
            assert process.poll() is None, process.communicate()[0]
            assert not select.select([master], [], [], 0)[0], "invalid feedback accepted"

            # Firmware can concatenate several feedback IDs in one USB transfer.
            os.write(master, (imu + motion + joint) * 40)
            for split in range(1, len(imu)):
                os.write(master, imu[:split])
                time.sleep(0.002)
                os.write(master, imu[split:])
                time.sleep(0.005)

            output = process.communicate(timeout=4)[0].decode()
            assert process.returncode == 0, output
            for marker in ("IMU_OK", "STALE_OK", "TIMEOUT_OK"):
                assert marker in output, output
            packet = b""
            while select.select([master], [], [], 0.05)[0]:
                packet += os.read(master, 1024)
            states = (1, 2, 0, 1, 2, 2)
            assert len(packet) == 49 * len(states), packet
            for index, state in enumerate(states):
                part = packet[index * 49:(index + 1) * 49]
                tick, = struct.unpack_from("<I", part, 4)
                angles = (-0.5, 0.25) if state == 1 else (0.0, 0.0)
                payload = bytes(28) + struct.pack("<ffBBB", *angles, 0, 0, state)
                assert part == master_frame(1, payload, tick), part
            mode = "explicit" if explicit_protocol else "default"
            print(f"PASS: {mode} MasterMachine v2 RX, TX, HOLD/LOST, CRC, stale/timeout")
    finally:
        if process is not None and process.poll() is None:
            process.kill()
            process.wait()
        os.close(master)
        os.close(slave)


def master_crc8(data):
    c = 0xff
    for byte in data:
        c ^= byte
        for _ in range(8):
            c = (c >> 1) ^ (0x8c if c & 1 else 0)
    return c


def master_crc16(data):
    c = 0xffff
    for byte in data:
        c ^= byte
        for _ in range(8):
            c = (c >> 1) ^ (0x8408 if c & 1 else 0)
    return c


def master_frame(command, payload, tick=1234):
    head = bytes((0x5a, len(payload) + 4, command))
    body = head + bytes((master_crc8(head),)) + struct.pack("<I", tick) + payload
    return body + struct.pack("<H", master_crc16(body))


if __name__ == "__main__":
    probe = sys.argv[1] if len(sys.argv) > 1 else "./build_ros2/cboard_serial_probe"
    for obsolete in ("legacy19", "seasky_v1", "master_machine_v1", "unknown"):
        reject_config(probe, f"serial_protocol: {obsolete}", "requires master_machine_v2")
    reject_config(probe, "receive_frame_size: 19", "Remove receive_frame_size")
    run_case(probe, explicit_protocol=False)
    run_case(probe, explicit_protocol=True)
