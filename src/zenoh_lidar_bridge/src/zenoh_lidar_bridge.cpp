/**
 * Minimal C++ Zenoh→ROS2 bridge for Airy96 LiDAR.
 * Subscribes to Zenoh keys, voxel-downsamples PointCloud2 preserving ALL fields, publishes to ROS2.
 * No coordinate transform — FAST-LIO handles that via IMU gravity initialization.
 */
#include <chrono>
#include <cmath>
#include <cstring>
#include <memory>
#include <string>
#include <unordered_map>
#include <vector>

#include "rclcpp/rclcpp.hpp"
#include "rclcpp/serialization.hpp"
#include "sensor_msgs/msg/imu.hpp"
#include "sensor_msgs/msg/point_cloud2.hpp"
#include "sensor_msgs/point_cloud2_iterator.hpp"

#include "zenoh.hxx"

using namespace zenoh;
using namespace std::chrono_literals;

static const char* ZENOH_ROUTER = "tcp/192.168.144.144:7447";
static const char* ZENOH_KEY_EXPR = "66/front_lidar/**";
static const float VOXEL_LEAF_SIZE = 0.15f;

class ZenohLidarBridge : public rclcpp::Node {
public:
    ZenohLidarBridge()
        : Node("zenoh_lidar_bridge")
    {
        lidar_pub_ = this->create_publisher<sensor_msgs::msg::PointCloud2>("/livox/lidar", 10);
        imu_pub_ = this->create_publisher<sensor_msgs::msg::Imu>("/livox/imu", 10);

        auto config = Config::create_default();
        config.insert_json5("connect/endpoints", std::string("[\"") + ZENOH_ROUTER + "\"]");
        config.insert_json5("scouting/multicast/enabled", "false");

        session_ = std::make_unique<Session>(Session::open(std::move(config)));

        auto on_sample = [this](const Sample& sample) {
            auto key = sample.get_keyexpr().as_string_view();
            auto payload_vec = sample.get_payload().as_vector();

            if (key.find("Imu") != std::string::npos) {
                auto msg = std::make_unique<sensor_msgs::msg::Imu>();
                rclcpp::SerializedMessage ser_msg;
                ser_msg.reserve(payload_vec.size());
                auto& rcl_msg = ser_msg.get_rcl_serialized_message();
                std::memcpy(rcl_msg.buffer, payload_vec.data(), payload_vec.size());
                rcl_msg.buffer_length = payload_vec.size();

                rclcpp::Serialization<sensor_msgs::msg::Imu> serializer;
                try {
                    serializer.deserialize_message(&ser_msg, msg.get());
                    msg->header.stamp = this->now();
                    imu_pub_->publish(std::move(msg));
                    imu_count_++;
                } catch (...) {}
            } else if (key.find("PointCloud2") != std::string::npos) {
                auto msg = std::make_unique<sensor_msgs::msg::PointCloud2>();
                rclcpp::SerializedMessage ser_msg;
                ser_msg.reserve(payload_vec.size());
                auto& rcl_msg = ser_msg.get_rcl_serialized_message();
                std::memcpy(rcl_msg.buffer, payload_vec.data(), payload_vec.size());
                rcl_msg.buffer_length = payload_vec.size();

                rclcpp::Serialization<sensor_msgs::msg::PointCloud2> serializer;
                try {
                    serializer.deserialize_message(&ser_msg, msg.get());

                    auto msg_out = std::make_unique<sensor_msgs::msg::PointCloud2>();
                    downsample_preserve_fields(*msg, *msg_out, VOXEL_LEAF_SIZE);
                    msg_out->header.stamp = this->now();
                    msg_out->header.frame_id = msg->header.frame_id;

                    lidar_pub_->publish(std::move(msg_out));
                    pc_count_++;
                } catch (...) {}
            }
        };

        auto on_drop = []() {};

        auto keyexpr = session_->declare_keyexpr(KeyExpr(ZENOH_KEY_EXPR));
        sub_ = std::make_unique<Subscriber<void>>(
            session_->declare_subscriber(keyexpr, std::move(on_sample), std::move(on_drop)));

        timer_ = this->create_wall_timer(5s, [this]() {
            RCLCPP_INFO(this->get_logger(), "PC:%d IMU:%d in 5s", pc_count_, imu_count_);
            pc_count_ = 0;
            imu_count_ = 0;
        });

        RCLCPP_INFO(this->get_logger(), "Zenoh bridge -> /livox/lidar(voxel %.1fm) + /livox/imu", VOXEL_LEAF_SIZE);
    }

private:
    using VoxelKey = std::tuple<int, int, int>;

    struct VoxelKeyHash {
        size_t operator()(const VoxelKey& k) const {
            return std::get<0>(k) * 73856093 ^ std::get<1>(k) * 19349663 ^ std::get<2>(k) * 83492791;
        }
    };

    void downsample_preserve_fields(
        const sensor_msgs::msg::PointCloud2& in,
        sensor_msgs::msg::PointCloud2& out,
        float leaf_size)
    {
        out.header = in.header;
        out.fields = in.fields;
        out.point_step = in.point_step;
        out.is_bigendian = in.is_bigendian;
        out.is_dense = in.is_dense;

        int x_off = -1, y_off = -1, z_off = -1;
        for (const auto& f : in.fields) {
            if (f.name == "x") x_off = f.offset;
            if (f.name == "y") y_off = f.offset;
            if (f.name == "z") z_off = f.offset;
        }
        if (x_off < 0 || y_off < 0 || z_off < 0) {
            out = in;
            return;
        }

        std::unordered_map<VoxelKey, size_t, VoxelKeyHash> voxel_map;
        const uint8_t* data = in.data.data();
        size_t num_points = in.data.size() / in.point_step;
        std::vector<size_t> kept_indices;

        for (size_t i = 0; i < num_points; i++) {
            const uint8_t* pt = data + i * in.point_step;
            float x, y, z;
            std::memcpy(&x, pt + x_off, sizeof(float));
            std::memcpy(&y, pt + y_off, sizeof(float));
            std::memcpy(&z, pt + z_off, sizeof(float));

            int vx = static_cast<int>(std::floor(x / leaf_size));
            int vy = static_cast<int>(std::floor(y / leaf_size));
            int vz = static_cast<int>(std::floor(z / leaf_size));
            VoxelKey vk(vx, vy, vz);

            if (voxel_map.find(vk) == voxel_map.end()) {
                voxel_map[vk] = i;
                kept_indices.push_back(i);
            }
        }

        out.height = 1;
        out.width = kept_indices.size();
        out.row_step = out.width * out.point_step;
        out.data.resize(out.row_step);

        uint8_t* out_data = out.data.data();
        for (size_t i = 0; i < kept_indices.size(); i++) {
            size_t src_idx = kept_indices[i];
            std::memcpy(out_data + i * in.point_step,
                        data + src_idx * in.point_step,
                        in.point_step);
        }
    }

    rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr lidar_pub_;
    rclcpp::Publisher<sensor_msgs::msg::Imu>::SharedPtr imu_pub_;
    std::unique_ptr<Session> session_;
    std::unique_ptr<Subscriber<void>> sub_;
    rclcpp::TimerBase::SharedPtr timer_;
    int pc_count_ = 0;
    int imu_count_ = 0;
};

int main(int argc, char* argv[]) {
    rclcpp::init(argc, argv);
    rclcpp::spin(std::make_shared<ZenohLidarBridge>());
    rclcpp::shutdown();
    return 0;
}
