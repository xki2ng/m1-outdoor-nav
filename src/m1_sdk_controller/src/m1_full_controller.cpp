/**
 * M1 全功能控制器 (方案B - 单进程单线程)
 * 编译: colcon build --packages-select m1_sdk_controller
 * 运行: ros2 run m1_sdk_controller m1_full_controller
 */
#include "robot_sdk/sdk_client.hpp"
#include "rclcpp/rclcpp.hpp"
#include "geometry_msgs/msg/twist.hpp"
#include "std_srvs/srv/trigger.hpp"
#include "std_srvs/srv/set_bool.hpp"
#include "std_msgs/msg/string.hpp"
#include "m1_sdk_controller/srv/set_mode.hpp"
#include "m1_sdk_controller/srv/set_speed.hpp"
#include "m1_sdk_controller/srv/control_head.hpp"
#include "m1_sdk_controller/srv/set_stance.hpp"
#include "m1_sdk_controller/srv/set_imu_config.hpp"
#include "m1_sdk_controller/srv/camera_bitrate.hpp"
#include "m1_sdk_controller/msg/robot_state.hpp"
#include "m1_sdk_controller/msg/fault_info.hpp"
#include "m1_sdk_controller/msg/lux_data.hpp"
#include "m1_sdk_controller/msg/mc_data.hpp"
#include "sensor_msgs/msg/joint_state.hpp"
#include <thread>
#include <chrono>
#include <mutex>
#include <memory>
#include <vector>
#include <fstream>

using namespace std::chrono_literals;
namespace sdk = robot_sdk;
using Trigger = std_srvs::srv::Trigger;
using SetBool = std_srvs::srv::SetBool;

class M1FullController : public rclcpp::Node, public sdk::IDataCallback {
  using SrvControlHead = m1_sdk_controller::srv::ControlHead;
  using SrvSetStance   = m1_sdk_controller::srv::SetStance;
  using SrvSetImu      = m1_sdk_controller::srv::SetImuConfig;
  using SrvCamera      = m1_sdk_controller::srv::CameraBitrate;

public:
  M1FullController() : Node("m1_full_controller") {
    RCLCPP_INFO(get_logger(), "M1全功能控制器启动...");

    // 1. 创建 SDK Client
    sdk::ConnectionConfig cfg;
    cfg.connect_timeout_ms = 8000;
    client_ = std::make_unique<sdk::SDKClient>(
        [](const std::error_code&) {}, cfg, sdk::TransportProtocol::WebSocket);

    // 2. 创建 ROS2 接口 (在 Connect 之前，确保回调就绪)
    cmd_vel_sub_ = create_subscription<geometry_msgs::msg::Twist>(
        "/cmd_vel", 10,
        [this](geometry_msgs::msg::Twist::SharedPtr msg) {
          vx_ = msg->linear.x; vy_ = msg->linear.y; wz_ = msg->angular.z;
          last_cmd_ = now().nanoseconds();
        });

    state_pub_ = create_publisher<m1_sdk_controller::msg::RobotState>(
        "/robot_state", 10);
    fault_pub_ = create_publisher<m1_sdk_controller::msg::FaultInfo>(
        "/faults", 10);
    fault_snapshot_pub_ = create_publisher<std_msgs::msg::String>(
        "/faults_snapshot", 10);
    auto sensor_qos = rclcpp::QoS(10).best_effort();
    lux_pub_ = create_publisher<m1_sdk_controller::msg::LuxData>(
        "/lux_data", sensor_qos);
    mc_pub_ = create_publisher<m1_sdk_controller::msg::McData>(
        "/mc_data", sensor_qos);
    joint_state_pub_ = create_publisher<sensor_msgs::msg::JointState>(
        "/joint_states", sensor_qos);

    // 3. 注册数据回调 (必须在 Connect 之前，否则数据会丢失)
    client_->SetDataCallback(
        std::shared_ptr<sdk::IDataCallback>(this, [](sdk::IDataCallback*){}));
    RCLCPP_INFO(get_logger(), "数据回调已注册");

    // 4. 连接 M1 SDK
    RCLCPP_INFO(get_logger(), "连接 192.168.168.168:8081...");
    client_->Connect("192.168.168.168", "8081", true);

    auto t0 = std::chrono::steady_clock::now();
    while (!client_->IsConnected()) {
      if (std::chrono::duration_cast<std::chrono::milliseconds>(
              std::chrono::steady_clock::now() - t0).count() > 15000) {
        RCLCPP_FATAL(get_logger(), "连接超时!"); rclcpp::shutdown(); return;
      }
      std::this_thread::sleep_for(200ms);
    }
    RCLCPP_INFO(get_logger(), "SDK已连接");

    // 5. 获取控制权
    client_->TakeControl(5000);
    std::this_thread::sleep_for(500ms);
    RCLCPP_INFO(get_logger(), "控制权已获取");

    // 6. 开启传感器数据流
    client_->SetLuxConfig(true, 5000);
    client_->SetMcConfig(true, 5000);
    RCLCPP_INFO(get_logger(), "传感器数据流已开启 (Lux + MC)");

    // 姿态服务 (Trigger)
    add_trigger("/stand_up", [this](){ client_->StandUp(5000);
        std::this_thread::sleep_for(4s); is_standing_ = true; });
    add_trigger("/crawl", [this](){ client_->Crawl(5000);
        std::this_thread::sleep_for(2s); is_standing_ = false; });
    add_trigger("/lie_down", [this](){ client_->Crawl(5000);
        std::this_thread::sleep_for(2s); client_->LieDown(5000);
        is_standing_ = false; });
    add_trigger("/climb", [this](){ client_->Climb(5000); });
    add_trigger("/gait",  [this](){ client_->Gait(5000); });
    add_trigger("/slim",  [this](){ client_->Slim(5000); });
    add_trigger("/dsb",   [this](){ client_->DSB(5000); });
    add_trigger("/locked",[this](){ client_->Locked(5000); });
    add_trigger("/reverse_head_tail",
        [this](){ client_->ReverseHeadTail(5000); });
    add_trigger("/stop_robot",
        [this](){ vx_=vy_=wz_=0; client_->Move(0,0,0,1000); });
    add_trigger("/emergency_stop",
        [this](){ vx_=vy_=wz_=0; client_->SoftEmergencyStop(true,5000); });
    add_trigger("/release_emergency",
        [this](){ client_->SoftEmergencyStop(false,5000); });
    add_trigger("/reset_faults",
        [this](){
          // 三步重置：解除急停 → 释放控制权 → 重夺控制权
          client_->SoftEmergencyStop(false, 3000);
          std::this_thread::sleep_for(300ms);
          client_->ReleaseControl(3000);
          std::this_thread::sleep_for(500ms);
          client_->TakeControl(3000);
          RCLCPP_INFO(get_logger(), "故障重置完成");
        });

    // 速度档位
    add_trigger("/set_speed_low",  [this](){ client_->SetSpeed(1,5000); });
    add_trigger("/set_speed_mid",  [this](){ client_->SetSpeed(2,5000); });
    add_trigger("/set_speed_high", [this](){ client_->SetSpeed(3,5000); });

    // 运动模式
    add_trigger("/set_mode_general",  [this](){ client_->SetMode(1,5000); });
    add_trigger("/set_mode_inplace",  [this](){ client_->SetMode(2,5000); });
    add_trigger("/set_mode_stair",    [this](){ client_->SetMode(3,5000); });

    // 转向
    add_trigger("/turn_left",  [this](){ client_->Turn(1,5000); });
    add_trigger("/turn_right", [this](){ client_->Turn(2,5000); });

    // 控制权
    add_trigger("/take_control",    [this](){ client_->TakeControl(5000); });
    add_trigger("/release_control", [this](){ client_->ReleaseControl(5000); });

    // 灯光 (SetBool)
    add_setbool("/front_light", [this](bool on){ client_->FrontLight(on,5000); });
    add_setbool("/back_light", [this](bool on){ client_->BackLight(on,5000); });
    add_setbool("/auto_mode_light",
        [this](bool on){ client_->AutoModeLight(on,5000); });

    // 传感器配置
    add_setbool("/set_lux_config",
        [this](bool on){ client_->SetLuxConfig(on,5000); });
    add_setbool("/set_mc_config",
        [this](bool on){ client_->SetMcConfig(on,5000); });

    // 自定义服务
    srv_head_ = create_service<SrvControlHead>("/control_head",
        [this](const SrvControlHead::Request::SharedPtr req,
               SrvControlHead::Response::SharedPtr res) {
          client_->ControlHead(req->left_right, req->up_down, 5000);
          res->success = true;
        });

    srv_stance_ = create_service<SrvSetStance>("/set_stance",
        [this](const SrvSetStance::Request::SharedPtr req,
               SrvSetStance::Response::SharedPtr res) {
          auto ec = client_->HighLowStance(req->stance, 5000);
          if (ec) {
            res->success = false;
            res->message = ec.message();
            RCLCPP_WARN(get_logger(), "HighLowStance(%d) 失败: %s",
                        req->stance, ec.message().c_str());
          } else {
            res->success = true;
            res->message = "ok";
            RCLCPP_INFO(get_logger(), "HighLowStance(%d) 成功", req->stance);
          }
        });

    srv_imu_ = create_service<SrvSetImu>("/set_imu_config",
        [this](const SrvSetImu::Request::SharedPtr req,
               SrvSetImu::Response::SharedPtr res) {
          client_->SetImuConfig(req->freq, 5000);
          res->success = true;
        });

    srv_camera_ = create_service<SrvCamera>("/update_camera_bitrate",
        [this](const SrvCamera::Request::SharedPtr req,
               SrvCamera::Response::SharedPtr res) {
          sdk::CameraBitrateCmd cmd{req->camera_name,
                                    static_cast<uint32_t>(req->bps)};
          client_->UpdateCameraBitrate(cmd, 5000);
          res->success = true;
        });

    // Move 循环 — 50ms 低延迟 (验证稳定)
    move_timer_ = create_wall_timer(50ms, [this]() {
      if (!is_standing_) return;
      float vx, vy, wz;
      if (now().nanoseconds() - last_cmd_ > 500'000'000)
        vx = vy = wz = 0;
      else { vx = vx_; vy = vy_; wz = wz_; }
      client_->Move(vy, vx, wz, 200,
          [](const std::error_code&, std::size_t){});
    });

    // 状态发布
    state_timer_ = create_wall_timer(100ms, [this]() {
      std::lock_guard<std::mutex> lk(state_mutex_);
      state_pub_->publish(latest_);
    });

    // 故障快照定时发布 (2s 间隔, 5s 无回调则清空)
    last_fault_time_ = now();
    fault_snapshot_timer_ = create_wall_timer(2s, [this]() {
      std::lock_guard<std::mutex> lk(fault_mutex_);
      auto m = std_msgs::msg::String();
      if ((now() - last_fault_time_).seconds() > 5.0)
        m.data = "[]";
      else
        m.data = last_fault_json_;
      fault_snapshot_pub_->publish(m);
    });

    RCLCPP_INFO(get_logger(), "就绪 — 30+ 服务, cmd_vel, state/fault topic");
  }

  ~M1FullController() noexcept {
    vx_ = vy_ = wz_ = 0;
    client_->Move(0,0,0,1000);
    std::this_thread::sleep_for(500ms);
    client_->Disconnect(true);
  }

  // ── IDataCallback ──
  void OnRobotStateData(const sdk::RobotState& data) override {
    if (!state_pub_) return;
    std::lock_guard<std::mutex> lk(state_mutex_);
    auto& s = latest_;
    s.motion_status   = (int)data.motion_status;

    // 根据机器人实际状态更新 is_standing_（解决重启后状态不同步）
    auto ms = data.motion_status;
    // 只有卧倒状态禁止移动
    is_standing_ = (ms != sdk::MotionStatus::MOTION_STATUS_LIE_DOWN &&
                    ms != sdk::MotionStatus::MOTION_STATUS_UNKNOWN);
    s.sport_mode      = (int)data.sport_mode;
    s.speed_level     = (int)data.speed_level;
    s.speed_line      = data.speed.line;
    s.speed_translation = data.speed.translation;
    s.speed_angle     = data.speed.angle;
    s.mile_data       = data.mile_data;
    s.control_source  = (int)data.control_source;
    s.head_direction  = (int)data.head_direction;
    s.head_angle      = data.head_angle;
    s.battery_power1  = data.battery.power1;
    s.battery_power2  = data.battery.power2;
    s.battery_voltage1 = data.battery.voltage1;
    s.battery_voltage2 = data.battery.voltage2;
    s.battery_current1 = data.battery.current1;
    s.battery_current2 = data.battery.current2;
    s.battery_temp1   = data.battery.temperature1;
    s.battery_temp2   = data.battery.temperature2;
    s.battery_present1 = data.battery.present1;
    s.battery_present2 = data.battery.present2;
    s.front_fill_light = (int)data.front_fill_light;
    s.back_fill_light  = (int)data.back_fill_light;
    s.software_emergency_status = (int)data.software_emergency_status;
    s.hardware_emergency_status = (int)data.hardware_emergency_status;
    s.joint_names.clear(); s.joint_temps.clear();
    for (auto& [n,t] : data.joint_temps) {
      s.joint_names.push_back(n); s.joint_temps.push_back(t);
    }
    // Jetson CPU 温度 (thermal_zone0 = CPU, 值单位毫度)
    s.cpu_temp = read_cpu_temp();
  }

  void OnFaultData(const sdk::FaultDatas& data) override {
    // 构建 JSON 快照并缓存（定时器持续发布）
    {
      std::lock_guard<std::mutex> lk(fault_mutex_);
      last_fault_time_ = now();
      std::string json = "[";
      for (size_t i = 0; i < data.size(); i++) {
        if (i > 0) json += ",";
        json += "{\"code\":" + std::to_string(static_cast<int>(data[i].code)) +
                ",\"level\":" + std::to_string(static_cast<int>(data[i].level)) +
                ",\"message\":\"" + data[i].message + "\"}";
      }
      json += "]";
      last_fault_json_ = json;
    }
    // 同步发布单独消息 (保持 /faults 兼容)
    for (auto& f : data) {
      auto m = m1_sdk_controller::msg::FaultInfo();
      m.code = (int)f.code; m.level = (int)f.level; m.message = f.message;
      fault_pub_->publish(m);
    }
  }

  void OnMcData(const sdk::MotionData& data) override {
    if (!mc_pub_) return;
    auto m = m1_sdk_controller::msg::McData();
    m.quat = {data.quat[0], data.quat[1], data.quat[2], data.quat[3]};
    m.v_world     = {data.v_world[0], data.v_world[1], data.v_world[2]};
    m.position    = {data.position[0], data.position[1], data.position[2]};
    m.omega_world = {data.omega_world[0], data.omega_world[1], data.omega_world[2]};
    m.v_body      = {data.v_body[0], data.v_body[1], data.v_body[2]};
    m.omega_body  = {data.omega_body[0], data.omega_body[1], data.omega_body[2]};
    m.time_stamp  = data.time_stamp;
    mc_pub_->publish(m);
  }

  void OnLuxData(const sdk::LuxData& data) override {
    if (!lux_pub_) return;
    auto m = m1_sdk_controller::msg::LuxData();
    m.lux = data.lux;
    lux_pub_->publish(m);
  }

  void OnJointStateData(const sdk::JointStateData& data) override {
    if (!joint_state_pub_) return;
    auto m = sensor_msgs::msg::JointState();
    m.header.stamp = now();
    m.header.frame_id = "base_link";
    m.name = data.names;
    m.position = data.positions;
    m.velocity = data.velocities;
    m.effort = data.efforts;
    joint_state_pub_->publish(m);
  }
  void OnControlLost(const sdk::ControlLostInfo&) override {
    RCLCPP_WARN(get_logger(), "控制权丢失"); is_standing_ = false; }
  void OnControlAvailable(const sdk::ControlAvailableInfo&) override {
    RCLCPP_INFO(get_logger(), "控制权可用"); }

private:
  // 读取 Jetson CPU 温度 (°C), 失败返回 -1
  static float read_cpu_temp() {
    std::ifstream f("/sys/devices/virtual/thermal/thermal_zone0/temp");
    if (!f) {
      // fallback to zone1 (some platforms)
      f.open("/sys/devices/virtual/thermal/thermal_zone1/temp");
      if (!f) return -1.0f;
    }
    int millideg;
    f >> millideg;
    return static_cast<float>(millideg) / 1000.0f;
  }

  void add_trigger(const std::string& name, std::function<void()> fn) {
    auto srv = create_service<Trigger>(name,
        [fn](const Trigger::Request::SharedPtr, Trigger::Response::SharedPtr r){
          fn(); r->success = true; r->message = "ok"; });
    if (srv) {
      trigger_services_.push_back(srv);
      RCLCPP_INFO(get_logger(), "  service: %s", name.c_str());
    } else {
      RCLCPP_ERROR(get_logger(), "FAILED to create: %s", name.c_str());
    }
  }

  void add_setbool(const std::string& name, std::function<void(bool)> fn) {
    auto srv = create_service<SetBool>(name,
        [fn](const SetBool::Request::SharedPtr req,
             SetBool::Response::SharedPtr r){
          fn(req->data); r->success = true; r->message = "ok"; });
    if (srv) {
      setbool_services_.push_back(srv);
      RCLCPP_INFO(get_logger(), "  service: %s", name.c_str());
    } else {
      RCLCPP_ERROR(get_logger(), "FAILED to create: %s", name.c_str());
    }
  }

  std::unique_ptr<sdk::SDKClient> client_;
  rclcpp::Subscription<geometry_msgs::msg::Twist>::SharedPtr cmd_vel_sub_;
  rclcpp::Publisher<m1_sdk_controller::msg::RobotState>::SharedPtr state_pub_;
  rclcpp::Publisher<m1_sdk_controller::msg::FaultInfo>::SharedPtr fault_pub_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr fault_snapshot_pub_;
  rclcpp::Publisher<m1_sdk_controller::msg::LuxData>::SharedPtr lux_pub_;
  rclcpp::Publisher<m1_sdk_controller::msg::McData>::SharedPtr mc_pub_;
  rclcpp::Publisher<sensor_msgs::msg::JointState>::SharedPtr joint_state_pub_;
  rclcpp::TimerBase::SharedPtr move_timer_, state_timer_, fault_snapshot_timer_;
  rclcpp::Service<SrvControlHead>::SharedPtr srv_head_;
  rclcpp::Service<SrvSetStance>::SharedPtr srv_stance_;
  rclcpp::Service<SrvSetImu>::SharedPtr srv_imu_;
  rclcpp::Service<SrvCamera>::SharedPtr srv_camera_;

  // 故障快照状态
  std::string last_fault_json_ = "[]";
  rclcpp::Time last_fault_time_;
  std::mutex fault_mutex_;

  // 存储 Trigger/SetBool 服务指针，防止被回收
  std::vector<rclcpp::Service<Trigger>::SharedPtr> trigger_services_;
  std::vector<rclcpp::Service<SetBool>::SharedPtr> setbool_services_;

  std::atomic<float> vx_{0}, vy_{0}, wz_{0};
  std::atomic<int64_t> last_cmd_{0};
  std::atomic<bool> is_standing_{false};
  m1_sdk_controller::msg::RobotState latest_;
  std::mutex state_mutex_;
};

int main(int argc, char** argv) {
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<M1FullController>());
  rclcpp::shutdown();
}
