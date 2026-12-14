"""Linux PTY integration test; no camera or CBoard required."""
import os
import pty
import select
import struct
import subprocess
import sys
import tempfile
import threading
import time


def run_case(probe, frame_size=19, protocol="legacy19"):
    seasky = protocol == "seasky_v1"
    master_machine = protocol == "master_machine_v1"
    master, slave = pty.openpty()
    process = None
    thread = None
    try:
        with tempfile.NamedTemporaryFile(mode="w", suffix=".yaml") as config:
            config.write(
                f"serial_port: {os.ttyname(slave)}\n"
                f"receive_frame_size: {frame_size}\n"
                f"serial_protocol: {protocol}\n"
                "baudrate: 115200\nserial_timeout_ms: 300\n"
                "max_imu_age_ms: 100\n"
            )
            config.flush()
            process = subprocess.Popen(
                [probe, config.name], stdout=subprocess.PIPE, stderr=subprocess.STDOUT
            )
            def make_frame(values):
                if master_machine:
                    return master_frame(2, struct.pack("<6f", values[0], values[1], values[2],
                                                       0, 0, values[3]))
                data = b"\x55\xaa" + struct.pack("<4f", *values)
                if seasky:
                    return sea_frame(2, 0, struct.pack("<4f", *values))
                return data + bytes([sum(data) & 255]) if frame_size == 19 else data

            frame = make_frame((0, 0, 0, 1))

            def feed():
                time.sleep(0.05)
                for values in [(0, 0, 0, 0), (0, 0, 0, 10), (0, 0, 0, float("nan"))]:
                    os.write(master, b"noise" + make_frame(values))
                if frame_size == 19 or seasky:
                    # Plausible quaternion with an invalid checksum must not start the board.
                    bad = make_frame((1, 0, 0, 0))
                    bad = bad[:-1] + bytes([bad[-1] ^ 1])
                    for _ in range(10):
                        os.write(master, bad)
                        time.sleep(0.005)
                    assert not select.select([master], [], [], 0)[0], "bad checksum accepted"
                # Large bursts exercise bounded reads and multiple frames per read.
                os.write(master, frame * 100)
                for split in range(1, len(frame)):
                    os.write(master, frame[:split])
                    time.sleep(0.002)
                    os.write(master, frame[split:])
                    time.sleep(0.005)

            thread = threading.Thread(target=feed)
            thread.start()
            packet = b""
            deadline = time.monotonic() + 2
            expected_size = 49 if master_machine else (18 if seasky else 16)
            while len(packet) < expected_size and time.monotonic() < deadline:
                if select.select([master], [], [], 0.1)[0]:
                    packet += os.read(master, 1024)
            output = process.communicate(timeout=4)[0].decode()
            thread.join()
            expected = b"\xaa\x55\x01" + struct.pack("<hhff", 1, 0, 0.25, -0.5)
            expected += bytes([sum(expected[2:]) & 255])
            if seasky:
                expected = sea_frame(1, 1, struct.pack("<2f", 0.25, -0.5))
            if master_machine:
                assert len(packet) == 49, packet
                assert packet[:3] == b"\x5a\x2b\x01", packet
                assert packet[3] == master_crc8(packet[:3]), packet
                assert struct.unpack("<f", packet[36:40])[0] == -0.5, packet
                assert struct.unpack("<f", packet[40:44])[0] == 0.25, packet
                assert packet[44:47] == b"\x00\x00\x01", packet
                assert struct.unpack("<H", packet[-2:])[0] == master_crc16(packet[:-2]), packet
            else:
                assert packet == expected, (packet, expected)
            assert process.returncode == 0, output
            for marker in ["IMU_OK", "STALE_OK", "TIMEOUT_OK"]:
                assert marker in output, output
            name = "MasterMachine" if master_machine else ("SeaSky" if seasky else str(frame_size) + "-byte")
            print(f"PASS: {name} RX, fragments/bursts/noise, TX checksum, stale/timeout")
    finally:
        if thread is not None:
            thread.join()
        if process is not None and process.poll() is None:
            process.kill()
            process.wait()
        os.close(master)
        os.close(slave)


def sea_frame(command, flags, payload):
    head = b"\xa5" + struct.pack("<H", len(payload) + 2)
    c = 0
    for byte in head:
        c ^= byte
        for _ in range(8):
            c = ((c << 1) ^ (0x31 if c & 128 else 0)) & 255
    data = head + bytes([c]) + struct.pack("<HH", command, flags) + payload
    c = 0xffff
    for byte in data:
        c ^= byte
        for _ in range(8):
            c = (c >> 1) ^ (0xa001 if c & 1 else 0)
    return data + struct.pack("<H", c)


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
    for size in [18, 19]:
        run_case(sys.argv[1] if len(sys.argv) > 1 else "./build_clean/cboard_serial_probe", size)

    probe = sys.argv[1] if len(sys.argv) > 1 else "./build_clean/cboard_serial_probe"
    run_case(probe, protocol="seasky_v1")
    run_case(probe, protocol="master_machine_v1")
