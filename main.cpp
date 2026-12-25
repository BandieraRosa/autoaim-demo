#include "TalosIpc.hpp"

#include <atomic>
#include <chrono>
#include <cmath>
#include <csignal>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <fstream>
#include <iomanip>
#include <string>
#include <thread>

namespace
{
std::atomic<bool> g_running{true};

void HandleSignal(int) { g_running.store(false, std::memory_order_relaxed); }

struct Vec3
{
  float x{0.0f};
  float y{0.0f};
  float z{0.0f};
};

struct Quat
{
  float w{1.0f};
  float x{0.0f};
  float y{0.0f};
  float z{0.0f};
};

Quat NormalizeQuat(const float raw[4])
{
  const float n =
      std::sqrt(raw[0] * raw[0] + raw[1] * raw[1] + raw[2] * raw[2] + raw[3] * raw[3]);
  if (!(n > 1e-6f) || !std::isfinite(n))
  {
    return Quat{};
  }
  return Quat{raw[0] / n, raw[1] / n, raw[2] / n, raw[3] / n};
}

// 四元数共轭乘积 -> 用相邻两帧云台姿态反算当前机体角速度 (rad/s)
// 坐标系：ROS 前 X、左 Y、上 Z
Vec3 EstimateBodyGyro(const Quat& prev, const Quat& curr, float dt_s)
{
  if (!(dt_s > 1e-6f) || !std::isfinite(dt_s))
  {
    return Vec3{};
  }
  // dq = conj(prev) * curr
  float dw = prev.w * curr.w + prev.x * curr.x + prev.y * curr.y + prev.z * curr.z;
  float dx = prev.w * curr.x - prev.x * curr.w - prev.y * curr.z + prev.z * curr.y;
  float dy = prev.w * curr.y + prev.x * curr.z - prev.y * curr.w - prev.z * curr.x;
  float dz = prev.w * curr.z - prev.x * curr.y + prev.y * curr.x - prev.z * curr.w;
  if (dw < 0.0f)
  {
    dw = -dw;
    dx = -dx;
    dy = -dy;
    dz = -dz;
  }
  const float sin_half = std::sqrt(dx * dx + dy * dy + dz * dz);
  if (sin_half < 1e-6f)
  {
    return Vec3{2.0f * dx / dt_s, 2.0f * dy / dt_s, 2.0f * dz / dt_s};
  }
  const float angle = 2.0f * std::atan2(sin_half, dw);
  const float scale = angle / (sin_half * dt_s);
  return Vec3{dx * scale, dy * scale, dz * scale};
}

// 静止云台下的重力加速度向量 (m/s^2)，坐标系：ROS 前 X、左 Y、上 Z
Vec3 GravityInBodyFrame(const Quat& q)
{
  return Vec3{
      9.81f * 2.0f * (q.x * q.z - q.w * q.y),
      9.81f * 2.0f * (q.y * q.z + q.w * q.x),
      9.81f * (1.0f - 2.0f * (q.x * q.x + q.y * q.y)),
  };
}

// 从 ROS 前 X、左 Y、上 Z 四元数提取欧拉角 (rad)
// yaw 左转为正；pitch 低头为正、抬头为负（符合右手定则绕 +Y 左轴）
void QuatToRpyFlu(const Quat& q, float& roll, float& pitch, float& yaw)
{
  const float sinr_cosp = 2.0f * (q.w * q.x + q.y * q.z);
  const float cosr_cosp = 1.0f - 2.0f * (q.x * q.x + q.y * q.y);
  roll = std::atan2(sinr_cosp, cosr_cosp);

  const float sinp = 2.0f * (q.w * q.y - q.z * q.x);
  if (std::abs(sinp) >= 1.0f)
  {
    pitch = std::copysign(1.57079632679f, sinp);
  }
  else
  {
    pitch = std::asin(sinp);
  }

  const float siny_cosp = 2.0f * (q.w * q.z + q.x * q.y);
  const float cosy_cosp = 1.0f - 2.0f * (q.y * q.y + q.z * q.z);
  yaw = std::atan2(siny_cosp, cosy_cosp);
}

// 可选示例：如果设置了 AUTOAIM_DEMO_LOG_EXAMPLE=1 且存在 XR_EVAL_LOG，
// 演示如何按新版评测器格式写入识别结果 ("t":"d") 与直接 3D 预测点 ("t":"k", "pred")。
// 默认关闭，这样直接运行 autoaim_demo 时也能验证“不写任何内部日志也能完成评测”。
void AppendExampleEvalLog(std::ofstream& log, uint64_t seq, uint64_t sim_us,
                          const TalosIpc::CameraInfo& cam)
{
  const double cx = cam.cx;
  const double cy = cam.cy;
  log << std::fixed << std::setprecision(4)
      << "{\"t\":\"d\",\"seq\":" << seq
      << ",\"sim_us\":" << sim_us
      << ",\"lat_us\":1000"
      << ",\"armors\":[{\"c\":\"blue\",\"n\":2,\"pts\":["
      << "[" << (cx - 50.0) << "," << (cy - 20.0) << "],"
      << "[" << (cx - 50.0) << "," << (cy + 20.0) << "],"
      << "[" << (cx + 50.0) << "," << (cy + 20.0) << "],"
      << "[" << (cx + 50.0) << "," << (cy - 20.0) << "]"
      << "]}]}\n";

  // 仿真共享内存和评测真值默认都采用相机原点 + 前 X、左 Y、上 Z（"frame":"cam_flu" 可省略）
  log << "{\"t\":\"k\",\"seq\":" << seq
      << ",\"sim_us\":" << sim_us
      << ",\"lat_us\":1000"
      << ",\"trk\":true"
      << ",\"frame\":\"cam_flu\""
      << ",\"pred\":{"
      << "\"0\":[2.80,0.0,-0.245],"
      << "\"100\":[2.80,0.0,-0.245],"
      << "\"200\":[2.80,0.0,-0.245],"
      << "\"300\":[2.80,0.0,-0.245]"
      << "}}\n";
}

}  // namespace

int main()
{
  std::signal(SIGINT, HandleSignal);
  std::signal(SIGTERM, HandleSignal);

  // 1. 连接仿真器共享内存（不依赖 LibXR / OpenCV / OpenVINO / 原自瞄仓库）
  TalosIpc::TalosShmClient shm;
  std::printf("[autoaim_demo] waiting for Bevy simulator shared memory (%s)...\n",
              TalosIpc::SHM_PATH_META);
  std::fflush(stdout);

  bool ever_connected = false;
  while (g_running.load(std::memory_order_relaxed))
  {
    if (shm.TryConnect())
    {
      ever_connected = true;
      break;
    }
    std::this_thread::sleep_for(std::chrono::milliseconds(50));
  }
  if (!ever_connected)
  {
    return 0;
  }

  // 读取相机内参（1440x1080，无畸变）
  TalosIpc::CameraInfo cam_info{};
  for (int i = 0; i < 100 && g_running.load(std::memory_order_relaxed); ++i)
  {
    if (shm.ReadCameraInfo(cam_info))
    {
      break;
    }
    std::this_thread::sleep_for(std::chrono::milliseconds(10));
  }
  std::printf("[autoaim_demo] connected: camera=%ux%u fx=%.2f fy=%.2f cx=%.2f cy=%.2f\n",
              cam_info.width, cam_info.height, cam_info.fx, cam_info.fy, cam_info.cx,
              cam_info.cy);
  std::fflush(stdout);

  // 可选示例日志开关
  std::ofstream example_log;
  const char* log_flag = std::getenv("AUTOAIM_DEMO_LOG_EXAMPLE");
  const char* eval_log_path = std::getenv("XR_EVAL_LOG");
  if (log_flag != nullptr && std::strcmp(log_flag, "1") == 0 &&
      eval_log_path != nullptr && eval_log_path[0] != '\0')
  {
    example_log.open(eval_log_path, std::ios::out | std::ios::trunc);
  }

  bool have_prev = false;
  uint64_t prev_imu_ns = 0;
  Quat prev_quat{};
  uint64_t first_sim_ns = 0;
  uint64_t last_fire_sim_ns = 0;
  uint64_t frame_count = 0;

  while (g_running.load(std::memory_order_relaxed))
  {
    // 2. 同步读取一帧相机图像 + 对应时间戳 + 云台姿态/外参 + 对应时间戳
    //    注意：TryReadSynchronizedFrame 会同时消费图像和全部 4 路位姿，防止仿真握手阻塞。
    TalosIpc::ImageMeta img{};
    TalosIpc::PoseMeta poses[4]{};
    const uint8_t* rgb_ptr = nullptr;
    if (!shm.TryReadSynchronizedFrame(img, poses, rgb_ptr))
    {
      if (!shm.IsAlive())
      {
        std::printf("[autoaim_demo] simulator exited, shutting down cleanly.\n");
        std::fflush(stdout);
        break;
      }
      std::this_thread::sleep_for(std::chrono::microseconds(200));
      continue;
    }

    // 图像时间戳与云台姿态时间戳均为仿真时钟（单位：纳秒，换算微秒除以 1000）
    const uint64_t img_timestamp_ns = img.timestamp_ns;
    const auto& gimbal_pose = poses[static_cast<std::size_t>(TalosIpc::PoseIndex::Gimbal)];
    const auto& camera_pose = poses[static_cast<std::size_t>(TalosIpc::PoseIndex::Camera)];
    const auto& muzzle_pose = poses[static_cast<std::size_t>(TalosIpc::PoseIndex::Muzzle)];
    const uint64_t imu_timestamp_ns = gimbal_pose.timestamp_ns;

    // 图像像素格式：rgb_ptr 指向 1440 x 1080 x 3 的 RGB8 连续内存。
    // 如使用 OpenCV，可按下面两行转为 BGR 图：
    //   cv::Mat rgb(img.height, img.width, CV_8UC3, const_cast<uint8_t*>(rgb_ptr));
    //   cv::Mat bgr; cv::cvtColor(rgb, bgr, cv::COLOR_RGB2BGR);
    const uint8_t center_r =
        (rgb_ptr != nullptr && img.width > 0 && img.height > 0)
            ? rgb_ptr[(static_cast<std::size_t>(img.height / 2) * img.width + img.width / 2) * 3]
            : 0;

    // 云台 IMU 数据（坐标系：ROS 标准 前 X、左 Y、上 Z）
    const Quat gimbal_q = NormalizeQuat(gimbal_pose.quaternion);
    const float dt_s = (have_prev && imu_timestamp_ns > prev_imu_ns)
                           ? static_cast<float>(imu_timestamp_ns - prev_imu_ns) * 1e-9f
                           : 0.0f;
    const Vec3 imu_gyro = have_prev ? EstimateBodyGyro(prev_quat, gimbal_q, dt_s) : Vec3{};
    const Vec3 imu_accl = GravityInBodyFrame(gimbal_q);
    float roll_rad = 0.0f, pitch_rad = 0.0f, yaw_rad = 0.0f;
    QuatToRpyFlu(gimbal_q, roll_rad, pitch_rad, yaw_rad);
    prev_quat = gimbal_q;
    prev_imu_ns = imu_timestamp_ns;
    have_prev = true;

    // 可选：读取底盘观测信息（轮速、底盘角速度、线加速度等）与发射机构状态（弹速、热量）
    TalosIpc::ChassisObservation chassis{};
    shm.ReadChassisObservation(chassis);
    TalosIpc::RuntimeState rt{};
    shm.ReadRuntimeState(rt);

    if (first_sim_ns == 0)
    {
      first_sim_ns = img_timestamp_ns;
    }
    const double elapsed_s =
        static_cast<double>(img_timestamp_ns - first_sim_ns) * 1e-9;

    // 3. 在这里接入你的识别 -> 追踪 -> 弹道解算模块。
    //    本示例直接演示对准 s1 初始静止靶板（相机高约 0.464m，前装甲板中心高约 0.219m，
    //    水平距离约 2.80m，高度差 dz ≈ -0.245m），加上简单重力坠落抬头补偿。
    constexpr float kTargetDistM = 2.80f;
    constexpr float kTargetDzM = -0.245f;
    constexpr float kGravity = 9.81f;
    constexpr float kRadToDeg = 57.2957795f;
    const float bullet_speed = (rt.bullet_speed_mps > 1.0f) ? rt.bullet_speed_mps : 22.0f;
    const float geom_elev_rad = std::atan2(kTargetDzM, kTargetDistM);
    const float gravity_elev_rad =
        0.5f * kGravity * kTargetDistM / (bullet_speed * bullet_speed);
    const float total_elev_rad = geom_elev_rad + gravity_elev_rad;

    // 约定：
    //   yaw_deg   : 绝对世界偏航角（度），向左转（俯视逆时针）为正
    //   pitch_deg : 俯仰角（度），0 为水平，抬头为负、低头为正
    //   distance_m: > 0 表示目标有效；-1.0 表示无目标、停止跟踪
    //   fire_advice: 1 请求开火，0 保持停火
    //   yaw_vel_radps / pitch_vel_radps: 可选角速度前馈（rad/s），正负号同上
    const bool want_fire = (elapsed_s >= 0.5) &&
                           (last_fire_sim_ns == 0 ||
                            img_timestamp_ns >= last_fire_sim_ns + 250'000'000ULL) &&
                           (rt.launcher_enabled == 0U || rt.can_fire != 0U);
    if (want_fire)
    {
      last_fire_sim_ns = img_timestamp_ns;
    }

    TalosIpc::GimbalCmd cmd{};
    cmd.timestamp_ns = TalosIpc::SystemNowNs();
    cmd.yaw_deg = 0.0f;
    cmd.pitch_deg = -total_elev_rad * kRadToDeg;  // 抬头为负、低头为正
    cmd.distance_m = kTargetDistM;
    cmd.fire_advice = want_fire ? 1U : 0U;
    cmd.yaw_vel_radps = 0.0f;
    cmd.pitch_vel_radps = 0.0f;
    shm.PublishGimbalCmd(cmd);

    if (example_log.is_open())
    {
      AppendExampleEvalLog(example_log, img.seq, img_timestamp_ns / 1000ULL, cam_info);
    }

    ++frame_count;
    if (frame_count == 1 || frame_count % 250 == 0)
    {
      std::printf(
          "[autoaim_demo] frame=%llu img_t=%.3fs imu_t=%.3fs R0=%u "
          "rpy=(%.2f,%.2f,%.2f)deg gyro=(%.2f,%.2f,%.2f)rad/s accl=(%.2f,%.2f,%.2f) "
          "cam_off=(%.3f,%.3f,%.3f) muzzle_off=(%.3f,%.3f,%.3f) chassis_wz=%.2f "
          "shots=%u heat=%.1f/%.1f cmd=(yaw=%.2f,pit=%.2f,fire=%u)\n",
          static_cast<unsigned long long>(frame_count),
          static_cast<double>(img_timestamp_ns) * 1e-9,
          static_cast<double>(imu_timestamp_ns) * 1e-9,
          static_cast<unsigned>(center_r),
          roll_rad * kRadToDeg, pitch_rad * kRadToDeg, yaw_rad * kRadToDeg,
          imu_gyro.x, imu_gyro.y, imu_gyro.z,
          imu_accl.x, imu_accl.y, imu_accl.z,
          camera_pose.position[0], camera_pose.position[1], camera_pose.position[2],
          muzzle_pose.position[0], muzzle_pose.position[1], muzzle_pose.position[2],
          chassis.wz_radps,
          rt.shot_count, rt.current_heat, rt.heat_limit,
          cmd.yaw_deg, cmd.pitch_deg, static_cast<unsigned>(cmd.fire_advice));
      std::fflush(stdout);
    }
  }

  return 0;
}
