/**
 * M1 SDK Full Node - 完整的ROS2包装器
 * 
 * 完全接管机器人SDK，提供所有功能的ROS2接口
 * 导航控制和遥控互不冲突，通过控制模式管理
 * 
 * ====== SDK 全部接口包装 ======
 * 
 * --- 连接管理 ---
 * /m1/connect          (Trigger)   - 连接机器人
 * /m1/disconnect       (Trigger)   - 断开连接
 * /m1/take_control     (Trigger)   - 夺取控制权
 * /m1/release_control  (Trigger)   - 释放控制权
 * 
 * --- 姿态控制 ---
 * /m1/stand_up         (Trigger)   - 站立
 * /m1/lie_down         (Trigger)   - 卧倒
 * /m1/crawl            (Trigger)   - 匍匐
 * /m1/climb            (Trigger)   - 攀爬高台
 * /m1/gait             (Trigger)   - 步态模式
 * /m1/slim             (Trigger)   - 身体压缩
 * /m1/dsb              (Trigger)   - DSB
 * /m1/locked           (Trigger)   - 锁定关节
 * /m1/reverse_head_tail(Trigger)   - 头尾反转
 * 
 * --- 运动控制 ---
 * /cmd_vel (teleop)    (Twist)     - 遥控速度命令
 * /cmd_vel_nav         (Twist)     - 导航速度命令
 * /m1/set_mode         (SetMode)   - 设置运动模式
 * /m1/set_speed        (SetSpeed)  - 设置速度档位 1/2/3
 * 
 * --- 头部/姿态 ---
 * /m1/control_head     (ControlHead) - 控制头部
 * /m1/set_stance       (SetStance) - 高低姿态
 * 
 * --- 灯光 ---
 * /m1/front_light      (SetBool)   - 前灯
 * /m1/back_light       (SetBool)   - 后灯
 * /m1/auto_light       (SetBool)   - 自动灯光
 * 
 * --- 急停 ---
 * /m1/soft_estop       (SetBool)   - 软急停
 * /m1/hard_estop       (Trigger)   - 硬急停(停速度)
 * 
 * --- 传感器配置 ---
 * /m1/set_imu_config   (SetImuConfig) - IMU配置
 * /m1/set_lux_config   (SetBool)   - 光照传感器
 * /m1/set_mc_config    (SetBool)   - 运动数据
 * /m1/set_speed_report (SetBool)   - 速度报告
 * /m1/set_joint_config (SetBool)   - 关节状态
 * 
 * --- 摄像头 ---
 * /m1/camera_bitrate   (CameraBitrate) - 摄像头比特率
 * 
 * --- 模式切换 ---
 * /m1/switch_to_teleop (Trigger)   - 切换到遥控模式
 * /m1/switch_to_nav    (Trigger)   - 切换到导航模式
 * /m1/get_control_mode (Trigger)   - 查询当前模式
 * 
 * ====== 数据发布 ======
 * /m1/imu              (Imu)       - IMU数据
 * /m1/robot_state      (String/JSON) - 机器人完整状态
 * /m1/battery          (String/JSON) - 电池数据
 * /m1/faults           (String/JSON) - 故障信息
 * /m1/joint_states     (JointState) - 关节状态
 * /m1/odom             (Odometry)  - 里程计(来自SDK运动数据)
 */

#include <chrono>
#include <functional>
#include <memory>
#include <string>
#include <thread>
#include <atomic>
#include <mutex>

#include "rclcpp/rclcpp.hpp"
#include "geometry_msgs/msg/twist.hpp"
#include "sensor_msgs/msg/imu.hpp"
#include "sensor_msgs/msg/joint_state.hpp"
#include "nav_msgs/msg/odometry.hpp"
#include "std_msgs/msg/string.hpp"
#include "std_srvs/srv/trigger.hpp"
#include "std_srvs/srv/set_bool.hpp"

#include "m1_sdk_controller/srv/set_mode.hpp"
#include "m1_sdk_controller/srv/set_speed.hpp"
#include "m1_sdk_controller/srv/control_head.hpp"
#include "m1_sdk_controller/srv/set_stance.hpp"
#include "m1_sdk_controller/srv/set_imu_config.hpp"
#include "m1_sdk_controller/srv/camera_bitrate.hpp"

#include "robot_sdk/sdk_client.hpp"

using namespace std::chrono_literals;
using namespace robot_sdk;

// 控制模式
enum class ControlMode {
    TELEOP,     // 遥控模式 - 接受 /cmd_vel
    NAVIGATION  // 导航模式 - 接受 /cmd_vel_nav
};

class M1SDKNode : public rclcpp::Node {
public:
    M1SDKNode() : Node("m1_sdk_node") {
        // 声明参数
        this->declare_parameter("robot_ip", "192.168.168.168");
        this->declare_parameter("robot_port", "8081");
        this->declare_parameter("auto_connect", true);
        
        RCLCPP_INFO(this->get_logger(), "🚀 M1 SDK Node 启动中...");
        
        // 初始化 SDK 客户端
        init_sdk();
        
        // 创建所有服务
        create_all_services();
        
        // 创建所有发布者
        create_all_publishers();
        
        // 创建订阅者（遥控和导航双通道）
        create_subscribers();
        
        // 定时器
        move_timer_ = this->create_wall_timer(
            100ms, std::bind(&M1SDKNode::move_timer_callback, this));
        
        state_pub_timer_ = this->create_wall_timer(
            500ms, std::bind(&M1SDKNode::state_pub_timer_callback, this));
        
        RCLCPP_INFO(this->get_logger(), "✅ M1 SDK Node 就绪 (模式: TELEOP)");
        RCLCPP_INFO(this->get_logger(), "   %zu 个服务已注册", services_count_);
    }
    
    ~M1SDKNode() {
        running_ = false;
        if (move_thread_.joinable()) move_thread_.join();
        if (client_) {
            client_->Move(0, 0, 0, 1000, [](auto&, auto){});
            std::this_thread::sleep_for(500ms);
            client_->Disconnect(true, [](auto&){});
        }
    }

private:
    // ========== SDK 初始化 ==========
    void init_sdk() {
        std::string ip = this->get_parameter("robot_ip").as_string();
        std::string port = this->get_parameter("robot_port").as_string();
        
        RCLCPP_INFO(this->get_logger(), "连接机器人 %s:%s ...", ip.c_str(), port.c_str());
        
        ConnectionConfig cfg{.connect_timeout_ms = 8000, .auto_reconnect = true, .reconnect_interval_ms = 2000};
        client_ = std::make_unique<SDKClient>(
            [this](const std::error_code& ec) {
                RCLCPP_ERROR(this->get_logger(), "SDK错误: %s", ec.message().c_str());
            },
            cfg, TransportProtocol::WebSocket
        );
        
        // 设置数据回调
        auto data_cb = std::make_shared<M1DataCallback>(this);
        client_->SetDataCallback(data_cb);
        
        // 设置控制回调
        auto ctrl_cb = std::make_shared<M1ControlCallback>(this);
        client_->SetControlCallback(ctrl_cb);
        
        auto_connect_ = this->get_parameter("auto_connect").as_bool();
        if (auto_connect_) {
            connect_robot();
        }
    }
    
    void connect_robot() {
        if (client_->IsConnected()) {
            RCLCPP_INFO(this->get_logger(), "已经连接");
            return;
        }
        
        std::string ip = this->get_parameter("robot_ip").as_string();
        std::string port = this->get_parameter("robot_port").as_string();
        
        auto ec = client_->Connect(ip, port, true);
        if (ec) {
            RCLCPP_ERROR(this->get_logger(), "连接失败: %s", ec.message().c_str());
            return;
        }
        
        // 等待连接
        auto t0 = std::chrono::steady_clock::now();
        while (!client_->IsConnected() && running_) {
            if (std::chrono::duration_cast<std::chrono::milliseconds>(
                    std::chrono::steady_clock::now() - t0).count() > 10000) {
                RCLCPP_ERROR(this->get_logger(), "连接超时");
                return;
            }
            std::this_thread::sleep_for(200ms);
        }
        
        RCLCPP_INFO(this->get_logger(), "✅ 已连接到机器人");
        RCLCPP_INFO(this->get_logger(), "   版本: %s", client_->Version().c_str());
        RCLCPP_INFO(this->get_logger(), "   协议: %s", client_->ProtocolVersion().c_str());
        
        // 夺取控制权
        take_control_internal();
    }
    
    void take_control_internal() {
        if (!client_->IsConnected()) return;
        client_->TakeControl(5000, [](auto&, auto){});
        std::this_thread::sleep_for(500ms);
        RCLCPP_INFO(this->get_logger(), "✅ 控制权获取成功");
        has_control_ = true;
    }
    
    // ========== 创建所有服务 ==========
    void create_all_services() {
        // 连接管理
        srv_connect_ = create_trigger_srv("/m1/connect", &M1SDKNode::connect_callback);
        srv_disconnect_ = create_trigger_srv("/m1/disconnect", &M1SDKNode::disconnect_callback);
        srv_take_ctrl_ = create_trigger_srv("/m1/take_control", &M1SDKNode::take_control_callback);
        srv_release_ctrl_ = create_trigger_srv("/m1/release_control", &M1SDKNode::release_control_callback);
        
        // 姿态控制 (8个)
        srv_stand_ = create_trigger_srv("/m1/stand_up", &M1SDKNode::stand_callback);
        srv_lie_ = create_trigger_srv("/m1/lie_down", &M1SDKNode::lie_callback);
        srv_crawl_ = create_trigger_srv("/m1/crawl", &M1SDKNode::crawl_callback);
        srv_climb_ = create_trigger_srv("/m1/climb", &M1SDKNode::climb_callback);
        srv_gait_ = create_trigger_srv("/m1/gait", &M1SDKNode::gait_callback);
        srv_slim_ = create_trigger_srv("/m1/slim", &M1SDKNode::slim_callback);
        srv_dsb_ = create_trigger_srv("/m1/dsb", &M1SDKNode::dsb_callback);
        srv_locked_ = create_trigger_srv("/m1/locked", &M1SDKNode::locked_callback);
        srv_reverse_ = create_trigger_srv("/m1/reverse_head_tail", &M1SDKNode::reverse_callback);
        
        // 运动控制
        srv_set_mode_ = this->create_service<SetMode>("/m1/set_mode",
            std::bind(&M1SDKNode::set_mode_callback, this, std::placeholders::_1, std::placeholders::_2));
        srv_set_speed_ = this->create_service<SetSpeed>("/m1/set_speed",
            std::bind(&M1SDKNode::set_speed_callback, this, std::placeholders::_1, std::placeholders::_2));
        
        // 头部/姿态
        srv_control_head_ = this->create_service<ControlHead>("/m1/control_head",
            std::bind(&M1SDKNode::control_head_callback, this, std::placeholders::_1, std::placeholders::_2));
        srv_set_stance_ = this->create_service<SetStance>("/m1/set_stance",
            std::bind(&M1SDKNode::set_stance_callback, this, std::placeholders::_1, std::placeholders::_2));
        
        // 灯光
        srv_front_light_ = this->create_service<std_srvs::srv::SetBool>("/m1/front_light",
            std::bind(&M1SDKNode::front_light_callback, this, std::placeholders::_1, std::placeholders::_2));
        srv_back_light_ = this->create_service<std_srvs::srv::SetBool>("/m1/back_light",
            std::bind(&M1SDKNode::back_light_callback, this, std::placeholders::_1, std::placeholders::_2));
        srv_auto_light_ = this->create_service<std_srvs::srv::SetBool>("/m1/auto_light",
            std::bind(&M1SDKNode::auto_light_callback, this, std::placeholders::_1, std::placeholders::_2));
        
        // 急停
        srv_soft_estop_ = this->create_service<std_srvs::srv::SetBool>("/m1/soft_estop",
            std::bind(&M1SDKNode::soft_estop_callback, this, std::placeholders::_1, std::placeholders::_2));
        srv_hard_estop_ = create_trigger_srv("/m1/hard_estop", &M1SDKNode::hard_estop_callback);
        
        // 传感器配置
        srv_imu_config_ = this->create_service<SetImuConfig>("/m1/set_imu_config",
            std::bind(&M1SDKNode::imu_config_callback, this, std::placeholders::_1, std::placeholders::_2));
        srv_lux_config_ = this->create_service<std_srvs::srv::SetBool>("/m1/set_lux_config",
            std::bind(&M1SDKNode::lux_config_callback, this, std::placeholders::_1, std::placeholders::_2));
        srv_mc_config_ = this->create_service<std_srvs::srv::SetBool>("/m1/set_mc_config",
            std::bind(&M1SDKNode::mc_config_callback, this, std::placeholders::_1, std::placeholders::_2));
        srv_speed_report_ = this->create_service<std_srvs::srv::SetBool>("/m1/set_speed_report",
            std::bind(&M1SDKNode::speed_report_callback, this, std::placeholders::_1, std::placeholders::_2));
        srv_joint_config_ = this->create_service<std_srvs::srv::SetBool>("/m1/set_joint_config",
            std::bind(&M1SDKNode::joint_config_callback, this, std::placeholders::_1, std::placeholders::_2));
        
        // 摄像头
        srv_camera_ = this->create_service<CameraBitrate>("/m1/camera_bitrate",
            std::bind(&M1SDKNode::camera_bitrate_callback, this, std::placeholders::_1, std::placeholders::_2));
        
        // 模式切换
        srv_switch_teleop_ = create_trigger_srv("/m1/switch_to_teleop", &M1SDKNode::switch_to_teleop_callback);
        srv_switch_nav_ = create_trigger_srv("/m1/switch_to_nav", &M1SDKNode::switch_to_nav_callback);
        srv_get_mode_ = create_trigger_srv("/m1/get_control_mode", &M1SDKNode::get_control_mode_callback);
        
        services_count_ = 31;
    }
    
    // 辅助：创建 Trigger 服务
    rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr create_trigger_srv(
        const std::string& name,
        std::function<void(const std_srvs::srv::Trigger::Request::SharedPtr,
                           std_srvs::srv::Trigger::Response::SharedPtr)> callback) {
        return this->create_service<std_srvs::srv::Trigger>(name, callback);
    }
    
    // ========== 创建发布者 ==========
    void create_all_publishers() {
        pub_imu_ = this->create_publisher<sensor_msgs::msg::Imu>("/m1/imu", 10);
        pub_robot_state_ = this->create_publisher<std_msgs::msg::String>("/m1/robot_state", 10);
        pub_battery_ = this->create_publisher<std_msgs::msg::String>("/m1/battery", 10);
        pub_faults_ = this->create_publisher<std_msgs::msg::String>("/m1/faults", 10);
        pub_joint_ = this->create_publisher<sensor_msgs::msg::JointState>("/m1/joint_states", 10);
        pub_odom_ = this->create_publisher<nav_msgs::msg::Odometry>("/m1/odom", 10);
        pub_control_mode_ = this->create_publisher<std_msgs::msg::String>("/m1/control_mode", 10);
    }
    
    // ========== 创建订阅者（双通道） ==========
    void create_subscribers() {
        // 遥控通道
        sub_cmd_vel_ = this->create_subscription<geometry_msgs::msg::Twist>(
            "/cmd_vel", 10,
            [this](const geometry_msgs::msg::Twist::SharedPtr msg) {
                if (control_mode_ == ControlMode::TELEOP) {
                    std::lock_guard<std::mutex> lock(vel_mutex_);
                    target_vx_ = msg->linear.x;
                    target_vy_ = msg->linear.y;
                    target_wz_ = msg->angular.z;
                    last_cmd_time_ = this->now();
                }
            });
        
        // 导航通道
        sub_cmd_vel_nav_ = this->create_subscription<geometry_msgs::msg::Twist>(
            "/cmd_vel_nav", 10,
            [this](const geometry_msgs::msg::Twist::SharedPtr msg) {
                if (control_mode_ == ControlMode::NAVIGATION) {
                    std::lock_guard<std::mutex> lock(vel_mutex_);
                    target_vx_ = msg->linear.x;
                    target_vy_ = msg->linear.y;
                    target_wz_ = msg->angular.z;
                    last_cmd_time_ = this->now();
                }
            });
    }
    
    // ========== 服务回调 ==========
    
    // 连接管理
    void connect_callback(const std_srvs::srv::Trigger::Request::SharedPtr,
                          std_srvs::srv::Trigger::Response::SharedPtr res) {
        connect_robot();
        res->success = client_->IsConnected();
        res->message = res->success ? "已连接" : "连接失败";
    }
    
    void disconnect_callback(const std_srvs::srv::Trigger::Request::SharedPtr,
                             std_srvs::srv::Trigger::Response::SharedPtr res) {
        auto ec = client_->Disconnect(true);
        has_control_ = false;
        res->success = !ec;
        res->message = ec ? ec.message() : "已断开";
    }
    
    void take_control_callback(const std_srvs::srv::Trigger::Request::SharedPtr,
                                std_srvs::srv::Trigger::Response::SharedPtr res) {
        take_control_internal();
        res->success = has_control_;
        res->message = has_control_ ? "控制权已获取" : "获取控制权失败";
    }
    
    void release_control_callback(const std_srvs::srv::Trigger::Request::SharedPtr,
                                   std_srvs::srv::Trigger::Response::SharedPtr res) {
        client_->ReleaseControl(5000, [](auto&, auto){});
        has_control_ = false;
        res->success = true;
        res->message = "控制权已释放";
    }
    
    // 姿态控制
    #define DEFINE_POSTURE_CALLBACK(name, method, msg) \
    void name##_callback(const std_srvs::srv::Trigger::Request::SharedPtr, \
                         std_srvs::srv::Trigger::Response::SharedPtr res) { \
        auto ec = client_->method(5000, [](auto&, auto){}); \
        res->success = !ec; \
        res->message = ec ? ec.message() : msg; \
        RCLCPP_INFO(this->get_logger(), "%s: %s", msg, res->success ? "成功" : "失败"); \
    }
    
    DEFINE_POSTURE_CALLBACK(stand, StandUp, "站立命令已发送")
    DEFINE_POSTURE_CALLBACK(lie, LieDown, "卧倒命令已发送")
    DEFINE_POSTURE_CALLBACK(crawl, Crawl, "匍匐命令已发送")
    DEFINE_POSTURE_CALLBACK(climb, Climb, "攀爬命令已发送")
    DEFINE_POSTURE_CALLBACK(gait, Gait, "步态命令已发送")
    DEFINE_POSTURE_CALLBACK(slim, Slim, "压缩命令已发送")
    DEFINE_POSTURE_CALLBACK(dsb, DSB, "DSB命令已发送")
    DEFINE_POSTURE_CALLBACK(locked, Locked, "锁定命令已发送")
    
    #undef DEFINE_POSTURE_CALLBACK
    
    void reverse_callback(const std_srvs::srv::Trigger::Request::SharedPtr,
                          std_srvs::srv::Trigger::Response::SharedPtr res) {
        // ReverseHeadTail 没有 std::error_code 返回，直接调用
        client_->ReverseHeadTail(5000, [](auto&, auto){});
        res->success = true;
        res->message = "头尾反转命令已发送";
    }
    
    // 运动控制
    void set_mode_callback(const SetMode::Request::SharedPtr req,
                           SetMode::Response::SharedPtr res) {
        auto ec = client_->SetMode(req->mode, 5000, [](auto&, auto){});
        res->success = !ec;
        res->message = ec ? ec.message() : "模式已设置: " + std::to_string(req->mode);
    }
    
    void set_speed_callback(const SetSpeed::Request::SharedPtr req,
                            SetSpeed::Response::SharedPtr res) {
        auto ec = client_->SetSpeed(req->level, 5000, [](auto&, auto){});
        res->success = !ec;
        res->message = ec ? ec.message() : "速度档位: " + std::to_string(req->level);
    }
    
    // 头部控制
    void control_head_callback(const ControlHead::Request::SharedPtr req,
                                ControlHead::Response::SharedPtr res) {
        auto ec = client_->ControlHead(req->left_right, req->up_down, 5000, [](auto&, auto){});
        res->success = !ec;
        res->message = ec ? ec.message() : "头部控制已发送";
    }
    
    // 姿态
    void set_stance_callback(const SetStance::Request::SharedPtr req,
                             SetStance::Response::SharedPtr res) {
        auto ec = client_->HighLowStance(req->stance, 5000, [](auto&, auto){});
        res->success = !ec;
        res->message = ec ? ec.message() : "姿态设置: " + std::to_string(req->stance);
    }
    
    // 灯光
    #define DEFINE_LIGHT_CALLBACK(name, method) \
    void name##_callback(const std_srvs::srv::SetBool::Request::SharedPtr req, \
                         std_srvs::srv::SetBool::Response::SharedPtr res) { \
        auto ec = client_->method(req->data, 5000, [](auto&, auto){}); \
        res->success = !ec; \
        res->message = ec ? ec.message() : (req->data ? "已开启" : "已关闭"); \
    }
    
    DEFINE_LIGHT_CALLBACK(front_light, FrontLight)
    DEFINE_LIGHT_CALLBACK(back_light, BackLight)
    DEFINE_LIGHT_CALLBACK(auto_light, AutoModeLight)
    
    #undef DEFINE_LIGHT_CALLBACK
    
    // 急停
    void soft_estop_callback(const std_srvs::srv::SetBool::Request::SharedPtr req,
                             std_srvs::srv::SetBool::Response::SharedPtr res) {
        auto ec = client_->SoftEmergencyStop(req->data, 5000, [](auto&, auto){});
        res->success = !ec;
        res->message = ec ? ec.message() : (req->data ? "急停已激活" : "急停已解除");
    }
    
    void hard_estop_callback(const std_srvs::srv::Trigger::Request::SharedPtr,
                              std_srvs::srv::Trigger::Response::SharedPtr res) {
        // 硬急停：归零速度 + 软急停
        {
            std::lock_guard<std::mutex> lock(vel_mutex_);
            target_vx_ = target_vy_ = target_wz_ = 0.0;
        }
        client_->Move(0, 0, 0, 1000, [](auto&, auto){});
        auto ec = client_->SoftEmergencyStop(true, 5000, [](auto&, auto){});
        estop_active_ = true;
        res->success = !ec;
        res->message = "硬急停已激活";
    }
    
    // 传感器配置
    void imu_config_callback(const SetImuConfig::Request::SharedPtr req,
                             SetImuConfig::Response::SharedPtr res) {
        auto ec = client_->SetImuConfig(req->freq, 5000, [](auto&, auto){});
        res->success = !ec;
        res->message = ec ? ec.message() : "IMU频率: " + std::to_string(req->freq) + "Hz";
    }
    
    void lux_config_callback(const std_srvs::srv::SetBool::Request::SharedPtr req,
                             std_srvs::srv::SetBool::Response::SharedPtr res) {
        auto ec = client_->SetLuxConfig(req->data, 5000, [](auto&, auto){});
        res->success = !ec;
        res->message = ec ? ec.message() : (req->data ? "光照传感器已开启" : "光照传感器已关闭");
    }
    
    void mc_config_callback(const std_srvs::srv::SetBool::Request::SharedPtr req,
                            std_srvs::srv::SetBool::Response::SharedPtr res) {
        auto ec = client_->SetMcConfig(req->data, 5000, [](auto&, auto){});
        res->success = !ec;
        res->message = ec ? ec.message() : (req->data ? "运动数据已开启" : "运动数据已关闭");
    }
    
    void speed_report_callback(const std_srvs::srv::SetBool::Request::SharedPtr req,
                                std_srvs::srv::SetBool::Response::SharedPtr res) {
        auto ec = client_->SetSpeedReportConfig(req->data, 10, 5000, [](auto&, auto){});
        res->success = !ec;
        res->message = ec ? ec.message() : (req->data ? "速度报告已开启(10Hz)" : "速度报告已关闭");
    }
    
    void joint_config_callback(const std_srvs::srv::SetBool::Request::SharedPtr req,
                                std_srvs::srv::SetBool::Response::SharedPtr res) {
        auto ec = client_->SetJointStateConfig(req->data, 5000, [](auto&, auto){});
        res->success = !ec;
        res->message = ec ? ec.message() : (req->data ? "关节状态已开启" : "关节状态已关闭");
    }
    
    // 摄像头
    void camera_bitrate_callback(const CameraBitrate::Request::SharedPtr req,
                                  CameraBitrate::Response::SharedPtr res) {
        CameraBitrateCmd cmd;
        cmd.camera_name = req->camera_name;
        cmd.camera_bps = req->bps;
        auto ec = client_->UpdateCameraBitrate(cmd, 5000, [](auto&, auto){});
        res->success = !ec;
        res->message = ec ? ec.message() : "比特率已更新";
    }
    
    // 模式切换
    void switch_to_teleop_callback(const std_srvs::srv::Trigger::Request::SharedPtr,
                                    std_srvs::srv::Trigger::Response::SharedPtr res) {
        control_mode_ = ControlMode::TELEOP;
        res->success = true;
        res->message = "已切换到遥控模式(TELEOP)";
        RCLCPP_INFO(this->get_logger(), "🕹️  切换到遥控模式");
    }
    
    void switch_to_nav_callback(const std_srvs::srv::Trigger::Request::SharedPtr,
                                 std_srvs::srv::Trigger::Response::SharedPtr res) {
        control_mode_ = ControlMode::NAVIGATION;
        res->success = true;
        res->message = "已切换到导航模式(NAVIGATION)";
        RCLCPP_INFO(this->get_logger(), "🗺️  切换到导航模式");
    }
    
    void get_control_mode_callback(const std_srvs::srv::Trigger::Request::SharedPtr,
                                    std_srvs::srv::Trigger::Response::SharedPtr res) {
        res->success = true;
        std::string mode_str = (control_mode_ == ControlMode::TELEOP) ? "TELEOP" : "NAVIGATION";
        res->message = "当前模式: " + mode_str + 
                       " | 连接: " + std::string(client_->IsConnected() ? "是" : "否") +
                       " | 控制权: " + std::string(has_control_ ? "是" : "否");
    }
    
    // ========== 定时器回调 ==========
    
    void move_timer_callback() {
        if (!client_->IsConnected() || !has_control_) return;
        
        float vx, vy, wz;
        {
            std::lock_guard<std::mutex> lock(vel_mutex_);
            
            // 超时检查 (500ms)
            auto elapsed = (this->now() - last_cmd_time_).seconds();
            if (elapsed > 0.5) {
                vx = vy = wz = 0.0;
            } else {
                vx = target_vx_;
                vy = target_vy_;
                wz = target_wz_;
            }
        }
        
        // SDK的Move参数顺序: (left_right, forward_back, yaw)
        auto ec = client_->Move(
            vy,    // left_right = ROS的vy
            vx,    // forward_back = ROS的vx
            wz,    // yaw = ROS的wz
            100,
            [](auto&, auto){}
        );
        
        if ((std::abs(vx) > 0.01 || std::abs(vy) > 0.01 || std::abs(wz) > 0.01)) {
            RCLCPP_INFO_THROTTLE(this->get_logger(), *this->get_clock(), 1000,
                "Move: vx=%.2f vy=%.2f wz=%.2f [%s]",
                vx, vy, wz,
                control_mode_ == ControlMode::TELEOP ? "TEL" : "NAV");
        }
    }
    
    void state_pub_timer_callback() {
        // 发布控制模式
        auto mode_msg = std_msgs::msg::String();
        mode_msg.data = (control_mode_ == ControlMode::TELEOP) ? "TELEOP" : "NAVIGATION";
        pub_control_mode_->publish(mode_msg);
    }
    
    // ========== 数据回调类 ==========
    class M1DataCallback : public IDataCallback {
    public:
        explicit M1DataCallback(M1SDKNode* node) : node_(node) {}
        
        void OnImuData(const ImuData& data) override {
            auto msg = sensor_msgs::msg::Imu();
            msg.header.stamp = node_->now();
            msg.header.frame_id = "imu_link";
            msg.linear_acceleration.x = data.acc_x;
            msg.linear_acceleration.y = data.acc_y;
            msg.linear_acceleration.z = data.acc_z;
            msg.angular_velocity.x = data.gyro_x;
            msg.angular_velocity.y = data.gyro_y;
            msg.angular_velocity.z = data.gyro_z;
            msg.orientation.x = data.quat_x;
            msg.orientation.y = data.quat_y;
            msg.orientation.z = data.quat_z;
            msg.orientation.w = data.quat_w;
            node_->pub_imu_->publish(msg);
        }
        
        void OnMcData(const MotionData& data) override {
            // 发布里程计
            auto msg = nav_msgs::msg::Odometry();
            msg.header.stamp = node_->now();
            msg.header.frame_id = "odom";
            msg.child_frame_id = "base_link";
            msg.pose.pose.position.x = data.position[0];
            msg.pose.pose.position.y = data.position[1];
            msg.pose.pose.position.z = data.position[2];
            msg.pose.pose.orientation.w = data.quat[0];
            msg.pose.pose.orientation.x = data.quat[1];
            msg.pose.pose.orientation.y = data.quat[2];
            msg.pose.pose.orientation.z = data.quat[3];
            msg.twist.twist.linear.x = data.v_body[0];
            msg.twist.twist.linear.y = data.v_body[1];
            msg.twist.twist.linear.z = data.v_body[2];
            msg.twist.twist.angular.x = data.omega_body[0];
            msg.twist.twist.angular.y = data.omega_body[1];
            msg.twist.twist.angular.z = data.omega_body[2];
            node_->pub_odom_->publish(msg);
        }
        
        void OnRobotStateData(const RobotState& data) override {
            // 发布完整机器人状态(JSON)
            std::string json = robot_state_to_json(data);
            auto msg = std_msgs::msg::String();
            msg.data = json;
            node_->pub_robot_state_->publish(msg);
            
            // 单独发布电池数据
            std::string battery_json = battery_to_json(data.battery);
            auto bat_msg = std_msgs::msg::String();
            bat_msg.data = battery_json;
            node_->pub_battery_->publish(bat_msg);
        }
        
        void OnFaultData(const FaultDatas& data) override {
            std::string faults = "[";
            for (size_t i = 0; i < data.size(); i++) {
                if (i > 0) faults += ",";
                faults += "{\"code\":" + std::to_string(static_cast<int>(data[i].code)) +
                          ",\"level\":" + std::to_string(static_cast<int>(data[i].level)) +
                          ",\"message\":\"" + data[i].message + "\"}";
            }
            faults += "]";
            auto msg = std_msgs::msg::String();
            msg.data = faults;
            node_->pub_faults_->publish(msg);
        }
        
        void OnJointStateData(const JointStateData& data) override {
            auto msg = sensor_msgs::msg::JointState();
            msg.header.stamp = node_->now();
            msg.name = data.names;
            msg.position = data.positions;
            msg.velocity = data.velocities;
            msg.effort = data.efforts;
            node_->pub_joint_->publish(msg);
        }
        
        void OnControlLost(const ControlLostInfo&) override {
            node_->has_control_ = false;
            RCLCPP_WARN(node_->get_logger(), "⚠️  控制权丢失!");
        }
        
        void OnControlAvailable(const ControlAvailableInfo&) override {
            RCLCPP_INFO(node_->get_logger(), "控制权可用");
        }
        
    private:
        M1SDKNode* node_;
        
        static std::string robot_state_to_json(const RobotState& s) {
            char buf[1024];
            snprintf(buf, sizeof(buf),
                "{"
                "\"head_angle\":%.2f,"
                "\"front_light\":%d,"
                "\"back_light\":%d,"
                "\"auto_light\":%s,"
                "\"speed_level\":%d,"
                "\"soft_estop\":%d,"
                "\"hard_estop\":%d,"
                "\"head_dir\":%d,"
                "\"motion_status\":%d,"
                "\"sport_mode\":%d,"
                "\"battery1\":%.1f,"
                "\"battery2\":%.1f,"
                "\"voltage1\":%.1f,"
                "\"voltage2\":%.1f,"
                "\"speed_line\":%.2f,"
                "\"speed_trans\":%.2f,"
                "\"speed_angle\":%.2f,"
                "\"mileage\":%.1f,"
                "\"ctrl_source\":%d"
                "}",
                s.head_angle,
                static_cast<int>(s.front_fill_light),
                static_cast<int>(s.back_fill_light),
                s.auto_mode_light ? "true" : "false",
                static_cast<int>(s.speed_level),
                static_cast<int>(s.software_emergency_status),
                static_cast<int>(s.hardware_emergency_status),
                static_cast<int>(s.head_direction),
                static_cast<int>(s.motion_status),
                static_cast<int>(s.sport_mode),
                s.battery.power1, s.battery.power2,
                s.battery.voltage1, s.battery.voltage2,
                s.speed.line, s.speed.translation, s.speed.angle,
                s.mile_data,
                static_cast<int>(s.control_source)
            );
            return std::string(buf);
        }
        
        static std::string battery_to_json(const BatteryData& b) {
            char buf[512];
            snprintf(buf, sizeof(buf),
                "{"
                "\"power1\":%.1f,\"power2\":%.1f,"
                "\"voltage1\":%.1f,\"voltage2\":%.1f,"
                "\"temp1\":%.1f,\"temp2\":%.1f,"
                "\"current1\":%.1f,\"current2\":%.1f,"
                "\"present1\":%s,\"present2\":%s"
                "}",
                b.power1, b.power2,
                b.voltage1, b.voltage2,
                b.temperature1, b.temperature2,
                b.current1, b.current2,
                b.present1 ? "true" : "false",
                b.present2 ? "true" : "false"
            );
            return std::string(buf);
        }
    };
    
    // ========== 控制回调类 ==========
    class M1ControlCallback : public IControlCallback {
    public:
        explicit M1ControlCallback(M1SDKNode* node) : node_(node) {}
        
        void OnStandUp() override { RCLCPP_INFO(node_->get_logger(), "✅ 站立确认"); }
        void OnLieDown() override { RCLCPP_INFO(node_->get_logger(), "✅ 卧倒确认"); }
        void OnCrawl() override { RCLCPP_INFO(node_->get_logger(), "✅ 匍匐确认"); }
        void OnClimb() override { RCLCPP_INFO(node_->get_logger(), "✅ 攀爬确认"); }
        void OnSlim() override { RCLCPP_INFO(node_->get_logger(), "✅ 压缩确认"); }
        void OnDSB() override { RCLCPP_INFO(node_->get_logger(), "✅ DSB确认"); }
        void OnLocked() override { RCLCPP_INFO(node_->get_logger(), "✅ 锁定确认"); }
        void OnMode(int mode) override { RCLCPP_INFO(node_->get_logger(), "✅ 模式: %d", mode); }
        void OnSpeed(int level) override { RCLCPP_INFO(node_->get_logger(), "✅ 速度档: %d", level); }
        void OnSoftEmergencyStop(bool on) override { RCLCPP_INFO(node_->get_logger(), "✅ 急停: %s", on ? "ON" : "OFF"); }
        
    private:
        M1SDKNode* node_;
    };
    
    // ========== 成员变量 ==========
    std::unique_ptr<SDKClient> client_;
    std::atomic<bool> running_{true};
    std::atomic<bool> has_control_{false};
    std::atomic<bool> auto_connect_{true};
    std::atomic<bool> estop_active_{false};
    std::atomic<ControlMode> control_mode_{ControlMode::TELEOP};
    
    // 速度
    std::mutex vel_mutex_;
    float target_vx_ = 0.0, target_vy_ = 0.0, target_wz_ = 0.0;
    rclcpp::Time last_cmd_time_;
    
    // 定时器
    rclcpp::TimerBase::SharedPtr move_timer_;
    rclcpp::TimerBase::SharedPtr state_pub_timer_;
    std::thread move_thread_;
    
    // 服务
    rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr srv_connect_, srv_disconnect_, srv_take_ctrl_, srv_release_ctrl_;
    rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr srv_stand_, srv_lie_, srv_crawl_, srv_climb_;
    rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr srv_gait_, srv_slim_, srv_dsb_, srv_locked_, srv_reverse_;
    rclcpp::Service<SetMode>::SharedPtr srv_set_mode_;
    rclcpp::Service<SetSpeed>::SharedPtr srv_set_speed_;
    rclcpp::Service<ControlHead>::SharedPtr srv_control_head_;
    rclcpp::Service<SetStance>::SharedPtr srv_set_stance_;
    rclcpp::Service<std_srvs::srv::SetBool>::SharedPtr srv_front_light_, srv_back_light_, srv_auto_light_;
    rclcpp::Service<std_srvs::srv::SetBool>::SharedPtr srv_soft_estop_;
    rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr srv_hard_estop_;
    rclcpp::Service<SetImuConfig>::SharedPtr srv_imu_config_;
    rclcpp::Service<std_srvs::srv::SetBool>::SharedPtr srv_lux_config_, srv_mc_config_, srv_speed_report_, srv_joint_config_;
    rclcpp::Service<CameraBitrate>::SharedPtr srv_camera_;
    rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr srv_switch_teleop_, srv_switch_nav_, srv_get_mode_;
    size_t services_count_ = 0;
    
    // 发布者
    rclcpp::Publisher<sensor_msgs::msg::Imu>::SharedPtr pub_imu_;
    rclcpp::Publisher<std_msgs::msg::String>::SharedPtr pub_robot_state_, pub_battery_, pub_faults_, pub_control_mode_;
    rclcpp::Publisher<sensor_msgs::msg::JointState>::SharedPtr pub_joint_;
    rclcpp::Publisher<nav_msgs::msg::Odometry>::SharedPtr pub_odom_;
    
    // 订阅者（双通道）
    rclcpp::Subscription<geometry_msgs::msg::Twist>::SharedPtr sub_cmd_vel_;
    rclcpp::Subscription<geometry_msgs::msg::Twist>::SharedPtr sub_cmd_vel_nav_;
};

int main(int argc, char* argv[]) {
    rclcpp::init(argc, argv);
    auto node = std::make_shared<M1SDKNode>();
    rclcpp::spin(node);
    rclcpp::shutdown();
    return 0;
}
