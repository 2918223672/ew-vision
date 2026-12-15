# ew-vision

**ew-vision 是 RoboMaster 哨兵机器人在 Linux 小电脑上运行的单相机视觉工程。** 代码使用 C++17，仓库里有主程序和仿真程序的源码、相机接口、通用工具和配置样例。C 板固件由独立的 `ew-control` 工程维护。

想从一个小例子读起，可以先打开 [camera_test.cpp](auto-aim/tests/camera_test.cpp)。这个例子的取图循环展示了工程里几种常见的写法：从配置创建对象、通过统一接口读数据、用时间戳计算指标，以及在退出时释放资源。

## 代码是怎么组织的

[根目录的 CMakeLists.txt](CMakeLists.txt) 把 [auto-aim/](auto-aim/) 加入工程。具体哪些文件组成库、哪些文件有独立的 `main()`，写在[模块构建文件](auto-aim/CMakeLists.txt)里。

| 想了解的问题 | 从哪里读 | 重点看什么 |
| --- | --- | --- |
| 程序从哪里开始？ | [src/](auto-aim/src/) | 主程序和仿真程序有各自的入口。先看循环外创建了哪些对象，再看循环内哪些操作会重复执行。 |
| 数据从哪里来？ | [io/](auto-aim/io/) | 相机和仿真输入分别封装。上层使用图像、时间戳等 C++ 类型，设备相关的代码留在实现里。 |
| 哪些代码属于项目业务？ | [tasks/](auto-aim/tasks/) | 视觉处理代码按职责拆成多个类，模块对外提供的函数在对应的头文件里。 |
| 哪些代码可以单独读？ | [tools/](auto-aim/tools/) | 配置读取、日志、线程间队列、图像工具和文件录制。 |
| 配置和数据放在哪里？ | [configs/](auto-aim/configs/) · [assets/](auto-aim/assets/) | YAML 保存参数，模型文件单独存放。 |
| 示例程序和辅助工具在哪里？ | [tests/](auto-aim/tests/) · [calibration/](auto-aim/calibration/) | 其中有带独立入口的可执行程序和脚本。部分示例需要人工观察输出，不能把它们都当作自动化单元测试。 |

## 主程序和仿真程序共用哪些代码？

这两个程序各有一个 `main()`。如果把[模块 CMake 文件](auto-aim/CMakeLists.txt)中两条 `target_link_libraries` 声明并排看，就能看出哪些代码被复用、哪些代码负责不同的输入。

| 入口 | 直接链接的库 | 入口负责什么 |
| --- | --- | --- |
| [standard.cpp](auto-aim/src/standard.cpp) | `auto_aim`、`tools`、`io` | 解析命令行、读取配置，创建相机等对象，并在主循环里读取图像。 |
| [auto_aim_sim.cpp](auto-aim/src/auto_aim_sim.cpp) | `auto_aim`、`tools`、`sim_io` | 通过 `SimClient` 接收仿真数据，使用仿真帧里的图像和时间信息。 |

两个入口都使用[视觉业务库](auto-aim/tasks/auto_aim/CMakeLists.txt)和[公共工具库](auto-aim/tools/CMakeLists.txt)。输入的区别可以在 [io/CMakeLists.txt](auto-aim/io/CMakeLists.txt) 里看到：`io` 包含设备相关实现，`sim_io` 由 `sim_client.cpp` 单独组成。读仿真输入的数据结构时，可以从 [SimFrame](auto-aim/io/sim_client.hpp) 开始。

这两个入口还共用 [tools::Exiter](auto-aim/tools/exiter.cpp)。它在构造时注册 `SIGINT` 处理函数。按下 Ctrl+C 时，处理函数设置退出标记，主循环在检查到标记后结束。这个设计把“收到退出请求”和“在正常流程中释放资源”分开了。

## 跟着一帧图像读代码

### 1. 为什么调用方只写了一行 `read()`？

在相机示例里，调用方准备两个变量，一次调用同时拿到图像和时间戳：

```cpp
cv::Mat img;
std::chrono::steady_clock::time_point timestamp;
camera.read(img, timestamp);
```

[相机头文件](auto-aim/io/camera.hpp)把接口和实现分开。这里的两个参数都是引用，所以 `read()` 可以直接写入调用方的变量。沿着这行代码往下读，会遇到三个角色：

- `io::Camera` 是调用方使用的对象。[构造函数](auto-aim/io/camera.cpp)读取 YAML，根据相机名称创建具体实现。
- `CameraBase` 规定了具体实现要提供的 `read()` 接口。外层的 `Camera::read()` 把调用转交给它所持有的对象。
- [HikRobot](auto-aim/io/hikrobot/hikrobot.cpp) 是当前的相机实现。采集线程把图像和时间戳放在同一个数据项里，读取线程一次取出这一对数据。

```mermaid
flowchart LR
    A[相机采集线程] -->|图像和时间戳| B[有界队列]
    B -->|取出一项| C[相机示例主循环]
    C --> D[统计帧间隔和亮度]
    C --> E[按需显示画面]
```

### 2. 为什么第一帧没有帧率？

[相机示例](auto-aim/tests/camera_test.cpp)收到第一张非空图像时，只记下起始时间。第二张到来后，才有两个时间点可以相减。这样，打开相机到拿到第一张图之间的等待时间就不会算进帧间隔。

例如，相邻两帧间隔 0.04 秒，瞬时帧率就是 `1 / 0.04 = 25 FPS`。平均帧率的分子则是 `frames - 1`：从第一帧到第十帧只有九段间隔。这个区别解释了示例中两种帧率为什么会不同。

## 后台录制：文件是怎么写出来的

[Recorder](auto-aim/tools/recorder.cpp) 是另一个使用队列的例子。它把提交数据和写磁盘分给两个线程。上面的相机示例没有创建 `Recorder`，因此查看画面时不会自动生成录像。

1. **提交数据。** `record()` 跳过空图像，按设定的采样间隔选择数据，把图像、配套数据和时间戳放进一个 [FrameData](auto-aim/tools/recorder.hpp) 对象。
2. **后台写入。** `save_to_file()` 从队列取出一项，将图像写到 AVI 文件，同时向同名 TXT 文件写一行记录。文件名使用系统日期和时间，记录中的相对时间使用单调时钟计算。
3. **结束录制。** 析构函数设置停止标志，尝试用一个空帧唤醒可能正在等待的写入线程，再通过 `join()` 等待线程结束，最后关闭文件。

这里有个容易忽略的细节：[ThreadSafeQueue](auto-aim/tools/thread_safe_queue.hpp) 的 `pop()` 在队列为空时会等待，`push()` 在队列已满时的行为则由模板参数决定。录制器使用容量为 1 的默认队列。如果上一项还没取走，新提交的一项会被舍弃。因此，调用 `record()` 的次数不等于最终写入的视频帧数。

## 配置、日志和录像

[相机构造函数](auto-aim/io/camera.cpp)先用 `tools::load()` 将 YAML 文件读成节点，再用 `tools::read<T>()` 读取具体字段。比如，相机名称读作字符串，曝光时间读作浮点数。[yaml.hpp](auto-aim/tools/yaml.hpp) 把文件打不开、语法解析失败、缺少必需字段分别记录到日志。这个封装只负责经过它的调用；代码里也能看到直接调用 `YAML::LoadFile()` 的地方。

| 位置 | 内容 |
| --- | --- |
| `logs/` | [日志模块](auto-aim/tools/logger.cpp)同时把消息写到终端和按时间命名的日志文件。 |
| `records/` | 录制器创建的本地目录，同一次录制的 `.avi` 和 `.txt` 使用相同的文件名主体。 |

这两个目录都相对于**进程工作目录**。例如，工作目录是仓库根目录时，日志写在 `logs/`；工作目录是 `auto-aim/` 时，日志写在 `auto-aim/logs/`。这些输出由 [.gitignore](.gitignore) 排除，克隆仓库后看不到本机的历史日志和录像。

## 项目来源

本项目基于 [同济 SuperPower 的 sp_vision_25](https://github.com/TongjiSuperPower/sp_vision_25) 整理，沿用 [MIT 许可证](LICENSE)。
