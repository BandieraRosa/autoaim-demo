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
  - `distance_m`：仅作“目标是否有效”的标志位（`-1.0` 表示无目标、停止跟踪；填其他有限值如 `1.0` 表示目标有效、驱动云台，仿真器不拿该数值计算弹道）。
  - `fire_advice`：`1` 请求开火，`0` 保持停火。
  - `yaw_vel_radps` / `pitch_vel_radps`：可选角速度前馈（rad/s）。

## 坐标与角度约定

仿真器共享内存与评测真值统一采用右手坐标系：
- **原点**：当前相机位置。
- **坐标轴**：**`x` 轴向前、`y` 轴向左、`z` 轴向上**。
- **云台角度**：`yaw_deg` 向左转（俯视逆时针）为正；`pitch_deg` 水平为 `0`，**抬头为负、低头为正**。

## 联调与运行 `S1–S6` 评测

先在 `bevy_robomaster_simulator` 仓库编译 Release 版本（`cargo build --release`），然后即可直接联调或批量评测。

### 交互式单局演示

```bash
cd ../bevy_robomaster_simulator
./eval/run_demo.sh ../autoaim-demo/build/autoaim_demo
```

### 批量场景评测

```bash
cd ../bevy_robomaster_simulator
python3 eval/run_exam.py \
  --scenarios s1_public s2_public s3_public s4_public s5_public s6_public \
  --student-cmd ../autoaim-demo/build/autoaim_demo \
  --display :0
```

评测默认只依据仿真器物理结果计算命中率、核心区命中、散布半径、综合得分（`命中数 × √命中率`）、数值安全性、防作弊状态和仿真端测得的响应延迟，不要求程序必须输出内部日志。

如果你想额外统计识别率、角点误差或预测误差，可以在环境变量 `XR_EVAL_LOG` 指向的文件中按行写入 JSON 日志：
- 识别结果：`{"t":"d","sim_us":...,"armors":[{"c":"blue","n":2,"pts":[[u,v],...]}]}`（颜色兼容 `"red"/"blue"` 或 `0/1`，数字兼容整数或字符串，角点顺序 `[左上, 左下, 右下, 右上]`，原生 `1440×1080` 像素）
- 预测结果：`{"t":"k","sim_us":...,"trk":true,"pred":{"0":[x,y,z],"100":[...],"200":[...],"300":[...]}}`（默认按相机原点 + `x` 前、`y` 左、`z` 上坐标系解读，也支持单个点或多块装甲板列表）
