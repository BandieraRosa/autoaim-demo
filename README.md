# autoaim-demo

不依赖 `LibXR` / `XRobot` 的极简 C++ 直连示例，通过子模块 [`Bandieraaaa/BevyBridge`](https://github.com/Bandieraaaa/BevyBridge) 里的 `TalosIpc.hpp` 直接连接 `bevy_robomaster_simulator` 共享内存。

## 拉取与编译

```bash
git clone --recursive https://github.com/BandieraRosa/autoaim-demo.git
cd autoaim-demo
cmake -S . -B build -DCMAKE_BUILD_TYPE=Release
cmake --build build
```

## 收发接口（`BevyBridge/TalosIpc.hpp`）

- `TryReadSynchronizedFrame(img, poses, rgb_ptr)`：同步读取 `1440×1080×3` RGB8 彩色图、图像时间戳 `img.timestamp_ns`（纳秒），以及云台/相机/枪口位姿（`poses[0..3]`）。
- `ReadChassisObservation(chassis)` / `ReadRuntimeState(rt)`：读取底盘观测、弹速、热量和能否开火状态。
- `PublishGimbalCmd(cmd)`：发送云台目标角度、目标距离（`-1` 表示无目标）、开火请求和可选角速度前馈。

## 坐标约定

全部数据统一采用右手坐标系：**原点在相机位置，x 轴向前、y 轴向左、z 轴向上**。云台 `yaw_deg` 向左转（俯视逆时针）为正；`pitch_deg` 水平为 `0`，抬头为负、低头为正。

## 运行评测

评测脚本和 `S1–S6` 考题统一放在 `bevy_robomaster_simulator/eval/` 下：

```bash
cd ../bevy_robomaster_simulator
python3 eval/run_exam.py \
  --scenarios s1_public \
  --student-cmd ../autoaim-demo/build/autoaim_demo \
  --display :0
```
