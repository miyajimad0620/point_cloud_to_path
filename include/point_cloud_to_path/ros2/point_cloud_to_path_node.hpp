// Copyright 2025 miyajimad0620
//
// Licensed under the Apache License, Version 2.0 (the "License");
// you may not use this file except in compliance with the License.
// You may obtain a copy of the License at
//
//     http://www.apache.org/licenses/LICENSE-2.0
//
// Unless required by applicable law or agreed to in writing, software
// distributed under the License is distributed on an "AS IS" BASIS,
// WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
// See the License for the specific language governing permissions and
// limitations under the License.

#ifndef POINT_CLOUD_TO_PATH__ROS2__CONVERTER_NODE_HPP_
#define POINT_CLOUD_TO_PATH__ROS2__CONVERTER_NODE_HPP_

#include <memory>
#include <string>
#include <variant>

#include "Eigen/Dense"
#include "nav_msgs/msg/path.hpp"
#include "rclcpp/node.hpp"
#include "sensor_msgs/msg/point_cloud2.hpp"
#include "sensor_msgs/point_cloud2_iterator.hpp"
#include "visibility.hpp"

namespace point_cloud_to_path::ros2
{

class PointCloudToPathNode : public rclcpp::Node
{
  using PointCloudMsg = sensor_msgs::msg::PointCloud2;
  using PathMsg = nav_msgs::msg::Path;
  using PoseMsg = geometry_msgs::msg::PoseStamped;

public:
  static constexpr auto kDefaultNodeName = "point_cloud_to_path";

  POINT_CLOUD_TO_PATH__ROS2_PUBLIC
  inline PointCloudToPathNode(
    const std::string & node_name, const std::string node_namespace,
    const rclcpp::NodeOptions & options = rclcpp::NodeOptions())
  : rclcpp::Node(node_name, node_namespace, options),
    path_publisher_(this->create_path_publisher()),
    poses_subscription_(this->create_poses_subscription())
  {
  }

  POINT_CLOUD_TO_PATH__ROS2_PUBLIC
  explicit inline PointCloudToPathNode(
    const std::string & node_name, const rclcpp::NodeOptions & options = rclcpp::NodeOptions())
  : PointCloudToPathNode(node_name, "", options)
  {
  }

  POINT_CLOUD_TO_PATH__ROS2_PUBLIC
  explicit inline PointCloudToPathNode(const rclcpp::NodeOptions & options = rclcpp::NodeOptions())
  : PointCloudToPathNode(kDefaultNodeName, "", options)
  {
  }

  ~PointCloudToPathNode() override {}

private:
  rclcpp::Publisher<PathMsg>::SharedPtr create_path_publisher()
  {
    rclcpp::PublisherOptions publisher_options;
    publisher_options.qos_overriding_options = {
      rclcpp::QosPolicyKind::Depth, rclcpp::QosPolicyKind::Durability,
      rclcpp::QosPolicyKind::History, rclcpp::QosPolicyKind::Reliability};
    return this->create_publisher<PathMsg>("path", rclcpp::QoS(10), publisher_options);
  }

  rclcpp::Subscription<PointCloudMsg>::SharedPtr create_poses_subscription()
  {
    rclcpp::SubscriptionOptions subscription_options;
    subscription_options.qos_overriding_options = {
      rclcpp::QosPolicyKind::Depth, rclcpp::QosPolicyKind::Durability,
      rclcpp::QosPolicyKind::History, rclcpp::QosPolicyKind::Reliability};
    return this->create_subscription<PointCloudMsg>(
      "poses", rclcpp::QoS(10),
      [this](PointCloudMsg::ConstSharedPtr poses_msg) {this->convert(std::move(poses_msg));},
      subscription_options);
  }

  void convert(PointCloudMsg::ConstSharedPtr poses_msg)
  {
    auto path_msg = std::make_unique<PathMsg>();
    path_msg->header = poses_msg->header;
    path_msg->poses = this->create_pose_msg_data_array(*poses_msg);

    path_publisher_->publish(std::move(path_msg));
  }

  static inline std::vector<PoseMsg> create_pose_msg_data_array(const PointCloudMsg points_msg_data)
  {
    std::vector<PoseMsg> pose_msg_data_array;
    pose_msg_data_array.reserve(points_msg_data.width * points_msg_data.height);
    sensor_msgs::PointCloud2ConstIterator<float> iter_x(points_msg_data, "x");
    sensor_msgs::PointCloud2ConstIterator<float> iter_y(points_msg_data, "y");
    sensor_msgs::PointCloud2ConstIterator<float> iter_z(points_msg_data, "z");
    sensor_msgs::PointCloud2ConstIterator<float> iter_roll(points_msg_data, "roll");
    sensor_msgs::PointCloud2ConstIterator<float> iter_pitch(points_msg_data, "pitch");
    sensor_msgs::PointCloud2ConstIterator<float> iter_yaw(points_msg_data, "yaw");
    sensor_msgs::PointCloud2ConstIterator<std::uint64_t> iter_time(points_msg_data, "time");

    while (iter_x != iter_x.end()) {
      PoseMsg pose_msg_data;
      pose_msg_data.header.stamp.sec = *iter_time / static_cast<std::uint64_t>(1e9);
      pose_msg_data.header.stamp.nanosec =
        *iter_time - (pose_msg_data.header.stamp.sec * static_cast<std::uint64_t>(1e9));

      pose_msg_data.pose.position.x = *iter_x;
      pose_msg_data.pose.position.y = *iter_y;
      pose_msg_data.pose.position.z = *iter_z;

      Eigen::Quaterniond q;
      q = Eigen::AngleAxisd(*iter_yaw, Eigen::Vector3d::UnitZ()) *
        Eigen::AngleAxisd(*iter_pitch, Eigen::Vector3d::UnitY()) *
        Eigen::AngleAxisd(*iter_roll, Eigen::Vector3d::UnitX());
      pose_msg_data.pose.orientation.x = q.x();
      pose_msg_data.pose.orientation.y = q.y();
      pose_msg_data.pose.orientation.z = q.z();
      pose_msg_data.pose.orientation.w = q.w();

      pose_msg_data_array.push_back(pose_msg_data);

      ++iter_x;
      ++iter_y;
      ++iter_z;
      ++iter_roll;
      ++iter_pitch;
      ++iter_yaw;
      ++iter_time;
    }

    return pose_msg_data_array;
  }

  // donkey_fix publisher
  rclcpp::Publisher<PathMsg>::SharedPtr path_publisher_;

  // donkey_gps subscription
  rclcpp::Subscription<PointCloudMsg>::SharedPtr poses_subscription_;
};

}  // namespace point_cloud_to_path::ros2

#endif  // POINT_CLOUD_TO_PATH__ROS2__CONVERTER_NODE_HPP_
