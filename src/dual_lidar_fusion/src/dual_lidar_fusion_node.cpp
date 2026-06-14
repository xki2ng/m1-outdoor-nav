/**
 * Dual Lidar Fusion Node
 * 
 * 融合前后两个Ariy96激光雷达的点云
 * - 订阅 /front_lidar, /rear_lidar (从Zenoh桥接)
 * - 使用TF变换到base_link
 * - 合并输出 /merged_pointcloud
 * 
 * 高性能C++实现，避免Python开销
 * 
 * Author: M1 Outdoor Nav Team
 * License: Apache-2.0
 */

#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <tf2_ros/transform_listener.h>
#include <tf2_ros/buffer.h>
#include <tf2_eigen/tf2_eigen.hpp>
#include <pcl_conversions/pcl_conversions.h>
#include <pcl/point_cloud.h>
#include <pcl/point_types.h>
#include <pcl/common/transforms.h>

#include <memory>
#include <string>
#include <mutex>

using PointT = pcl::PointXYZ;
using PointCloud = pcl::PointCloud<PointT>;

class DualLidarFusion : public rclcpp::Node {
public:
  DualLidarFusion() : Node("dual_lidar_fusion") {
    // 声明参数
    this->declare_parameter("target_frame", "base_link");
    this->declare_parameter("front_lidar_topic", "/front_lidar");
    this->declare_parameter("rear_lidar_topic", "/rear_lidar");
    this->declare_parameter("output_topic", "/merged_pointcloud");
    this->declare_parameter("timeout_sec", 0.1);
    
    target_frame_ = this->get_parameter("target_frame").as_string();
    front_topic_ = this->get_parameter("front_lidar_topic").as_string();
    rear_topic_ = this->get_parameter("rear_lidar_topic").as_string();
    output_topic_ = this->get_parameter("output_topic").as_string();
    timeout_sec_ = this->get_parameter("timeout_sec").as_double();
    
    RCLCPP_INFO(this->get_logger(), "Dual Lidar Fusion Node starting...");
    RCLCPP_INFO(this->get_logger(), "  Front: %s", front_topic_.c_str());
    RCLCPP_INFO(this->get_logger(), "  Rear:  %s", rear_topic_.c_str());
    RCLCPP_INFO(this->get_logger(), "  Output: %s", output_topic_.c_str());
    RCLCPP_INFO(this->get_logger(), "  Target frame: %s", target_frame_.c_str());
    
    // TF监听器
    tf_buffer_ = std::make_shared<tf2_ros::Buffer>(this->get_clock());
    tf_listener_ = std::make_shared<tf2_ros::TransformListener>(*tf_buffer_);
    
    // 订阅器
    front_sub_ = this->create_subscription<sensor_msgs::msg::PointCloud2>(
      front_topic_, rclcpp::SensorDataQoS(),
      std::bind(&DualLidarFusion::frontCallback, this, std::placeholders::_1));
    
    rear_sub_ = this->create_subscription<sensor_msgs::msg::PointCloud2>(
      rear_topic_, rclcpp::SensorDataQoS(),
      std::bind(&DualLidarFusion::rearCallback, this, std::placeholders::_1));
    
    // 发布器
    merged_pub_ = this->create_publisher<sensor_msgs::msg::PointCloud2>(
      output_topic_, 10);
    
    RCLCPP_INFO(this->get_logger(), "✅ Dual Lidar Fusion ready!");
  }

private:
  void frontCallback(const sensor_msgs::msg::PointCloud2::SharedPtr msg) {
    std::lock_guard<std::mutex> lock(front_mutex_);
    front_cloud_ = msg;
    tryMerge();
  }
  
  void rearCallback(const sensor_msgs::msg::PointCloud2::SharedPtr msg) {
    std::lock_guard<std::mutex> lock(rear_mutex_);
    rear_cloud_ = msg;
    tryMerge();
  }
  
  void tryMerge() {
    // 检查是否都有数据
    if (!front_cloud_ || !rear_cloud_) {
      return;
    }
    
    // 时间同步检查（简单策略：使用较新的时间戳）
    auto front_time = rclcpp::Time(front_cloud_->header.stamp);
    auto rear_time = rclcpp::Time(rear_cloud_->header.stamp);
    auto time_diff = std::abs((front_time - rear_time).seconds());
    
    if (time_diff > timeout_sec_) {
      RCLCPP_WARN_THROTTLE(this->get_logger(), *this->get_clock(), 1000,
                           "Front-rear time diff: %.3fs (threshold: %.3fs)",
                           time_diff, timeout_sec_);
    }
    
    // 使用较新的时间戳
    auto target_time = (front_time > rear_time) ? front_time : rear_time;
    
    // 转换点云
    PointCloud::Ptr front_pcl(new PointCloud);
    PointCloud::Ptr rear_pcl(new PointCloud);
    
    pcl::fromROSMsg(*front_cloud_, *front_pcl);
    pcl::fromROSMsg(*rear_cloud_, *rear_pcl);
    
    // 变换到target_frame
    PointCloud::Ptr front_transformed(new PointCloud);
    PointCloud::Ptr rear_transformed(new PointCloud);
    
    try {
      // 前雷达变换
      auto front_tf = tf_buffer_->lookupTransform(
        target_frame_, front_cloud_->header.frame_id, target_time,
        rclcpp::Duration::from_seconds(0.05));
      
      Eigen::Affine3d front_transform = tf2::transformToEigen(front_tf.transform);
      pcl::transformPointCloud(*front_pcl, *front_transformed, front_transform);
      
      // 后雷达变换
      auto rear_tf = tf_buffer_->lookupTransform(
        target_frame_, rear_cloud_->header.frame_id, target_time,
        rclcpp::Duration::from_seconds(0.05));
      
      Eigen::Affine3d rear_transform = tf2::transformToEigen(rear_tf.transform);
      pcl::transformPointCloud(*rear_pcl, *rear_transformed, rear_transform);
      
    } catch (const tf2::TransformException& ex) {
      RCLCPP_WARN_THROTTLE(this->get_logger(), *this->get_clock(), 1000,
                           "TF lookup failed: %s", ex.what());
      return;
    }
    
    // 合并点云
    PointCloud::Ptr merged(new PointCloud);
    *merged = *front_transformed + *rear_transformed;
    
    // 转换回ROS消息
    sensor_msgs::msg::PointCloud2 output;
    pcl::toROSMsg(*merged, output);
    output.header.stamp = target_time;
    output.header.frame_id = target_frame_;
    
    merged_pub_->publish(output);
    
    // 统计
    points_merged_ = merged->size();
    if (++merge_count_ % 10 == 0) {
      RCLCPP_INFO(this->get_logger(), 
                  "Merged %lu points (front: %lu, rear: %lu)",
                  points_merged_, front_pcl->size(), rear_pcl->size());
    }
  }
  
  // 成员变量
  std::string target_frame_;
  std::string front_topic_;
  std::string rear_topic_;
  std::string output_topic_;
  double timeout_sec_;
  
  std::shared_ptr<tf2_ros::Buffer> tf_buffer_;
  std::shared_ptr<tf2_ros::TransformListener> tf_listener_;
  
  rclcpp::Subscription<sensor_msgs::msg::PointCloud2>::SharedPtr front_sub_;
  rclcpp::Subscription<sensor_msgs::msg::PointCloud2>::SharedPtr rear_sub_;
  rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr merged_pub_;
  
  sensor_msgs::msg::PointCloud2::SharedPtr front_cloud_;
  sensor_msgs::msg::PointCloud2::SharedPtr rear_cloud_;
  
  std::mutex front_mutex_;
  std::mutex rear_mutex_;
  
  size_t points_merged_{0};
  size_t merge_count_{0};
};

int main(int argc, char** argv) {
  rclcpp::init(argc, argv);
  
  auto node = std::make_shared<DualLidarFusion>();
  rclcpp::spin(node);
  
  rclcpp::shutdown();
  return 0;
}
