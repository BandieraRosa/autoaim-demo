# autoaim-demo

对接 `bevy_robomaster_simulator` 仿真器的极简 C++20 自瞄接入示例。程序通过共享内存直接读取仿真器的彩色图像、姿态数据与发射机构状态，并把云台控制和开火指令写回仿真器；不绑定任何视觉库或框架，方便直接接入你自己的识别、追踪与弹道解算代码。

## 目录结构

- `main.cpp`：完整的共享内存收发示例，默认附带一个对准 `s1` 初始静止靶板并按重力坠落抬头的演示逻辑。
- `CMakeLists.txt`：最小构建配置，仅依赖 C++20 编译器和线程库。
- `BevyBridge/`：子模块仓库，本工程仅引用其中的共享内存协议头文件 `TalosIpc.hpp`。

## 拉取与编译

```bash
git clone --recursive https://github.com/BandieraRosa/autoaim-demo.git
cd autoaim-demo
cmake -S . -B build -DCMAKE_BUILD_TYPE=Release
cmake --build build
```

如果克隆时忘记加 `--recursive`，可以在仓库根目录补执行：

```bash
git submodule update --init --recursive
```

编译产物位于 `build/autoaim_demo`。

## 与 Bevy 仿真器的通信接口（`BevyBridge/TalosIpc.hpp`）

- `TryConnect()` / `IsAlive()`：连接 Bevy 仿真器共享内存会话并检测仿真器是否仍在运行（默认元数据路径 `/tmp/talos_ipc_meta`，图像池路径 `/tmp/talos_ipc_image_pool`）。
- `ReadCameraInfo(cam_info)`：读取相机分辨率和内参（默认 `1440×1080`，无畸变）。
- `TryReadSynchronizedFrame(img, poses, rgb_ptr)`：同步读取一帧 `1440×1080×3` 的 RGB8 彩色图像、仿真时钟纳秒时间戳 `img.timestamp_ns`，以及同步的 4 路位姿（云台 `Gimbal`、相机 `Camera`、枪口 `Muzzle`、底盘 `Chassis`）及其时间戳。如果使用 OpenCV 处理图像，可直接把 `rgb_ptr` 包装成 `cv::Mat` 后再转为 BGR：
  ```cpp
  cv::Mat rgb(img.height, img.width, CV_8UC3, const_cast<uint8_t*>(rgb_ptr));
  cv::Mat bgr;
  cv::cvtColor(rgb, bgr, cv::COLOR_RGB2BGR);
  ```
- `ReadChassisObservation(chassis)` / `ReadRuntimeState(rt)`：读取底盘角速度与加速度、实时弹速、当前热量、热量上限、冷却速率、发弹计数和当前能否开火状态。
- `PublishGimbalCmd(cmd)`：发送云台控制与开火指令：
  - `yaw_deg`：目标绝对偏航角（度）。
  - `pitch_deg`：目标俯仰角（度）。
  - `tracking`：`1` 表示锁定有效目标并驱动云台，`0` 表示无目标、停止跟踪。
  - `fire_advice`：`1` 请求开火，`0` 保持停火。
  - `yaw_vel_radps` / `pitch_vel_radps`：可选角速度前馈（rad/s）。

> 务必使用 `TryReadSynchronizedFrame` 同时消费图像和全部 4 路位姿，避免只读图像导致仿真器握手阻塞。

## 联调与评测

编译产物位于 `build/autoaim_demo`。

- 坐标与角度约定、硬件与物理参数、`S1–S6` 考题、评分规则、可选 `XR_EVAL_LOG` 日志格式及提交要求见 [Task.md](https://github.com/BandieraRosa/Task/blob/main/Task.md)。
- 仿真器环境准备、编译、交互式单局预览与自动评测脚本用法见 [bevy_robomaster_simulator/eval/README.md](https://github.com/BandieraRosa/bevy_robomaster_simulator/blob/exam/eval/README.md)。
