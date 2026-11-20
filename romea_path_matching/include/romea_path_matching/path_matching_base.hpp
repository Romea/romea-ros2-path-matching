// Copyright 2022 INRAE, French National Research Institute for Agriculture, Food and Environment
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

#ifndef ROMEA_PATH_MATCHING__PATH_MATCHING_BASE_HPP_
#define ROMEA_PATH_MATCHING__PATH_MATCHING_BASE_HPP_

// std
#include <tf2_ros/buffer.h>
#include <tf2_ros/transform_listener.h>
#include <memory>
#include <string>
#include <utility>

// ros
#include "rclcpp/rclcpp.hpp"
#include "rclcpp_lifecycle/lifecycle_node.hpp"
#include "nav_msgs/msg/odometry.hpp"
#include "romea_path_matching/path_comparator.hpp"
#include "std_srvs/srv/empty.hpp"

// romea
#include "romea_core_common/geometry/Pose2D.hpp"
#include "romea_core_common/geometry/Twist2D.hpp"
#include "romea_common_utils/publishers/diagnostic_publisher.hpp"
#include "romea_path_msgs/msg/path_matching_info2_d.hpp"
#include "romea_path_matching/path_matching_display.hpp"


namespace romea::ros2
{

class PathMatchingBase
{
public:
  using Odometry = nav_msgs::msg::Odometry;
  using PathMatchingInfo2D = romea_path_msgs::msg::PathMatchingInfo2D;
  using CallbackReturn = rclcpp_lifecycle::node_interfaces::LifecycleNodeInterface::CallbackReturn;
  using ResetSrv = std_srvs::srv::Empty;

public:
  explicit PathMatchingBase(const rclcpp::NodeOptions & options);

  virtual ~PathMatchingBase() = default;

  rclcpp::node_interfaces::NodeBaseInterface::SharedPtr
  get_node_base_interface() const;

  virtual void reset() = 0;

  CallbackReturn on_configure(const rclcpp_lifecycle::State &);

  CallbackReturn on_activate(const rclcpp_lifecycle::State &);

  CallbackReturn on_deactivate(const rclcpp_lifecycle::State &);

  [[nodiscard]] const std::string & get_frame_id() const { return path_frame_id_; }

  virtual std::optional<const core::PathSection2D *> get_current_section() const = 0;

protected:
  virtual void timer_callback_() = 0;

  virtual void process_odom_(const Odometry & msg) = 0;

  void reset_srv_callback_(ResetSrv::Request::SharedPtr, ResetSrv::Response::SharedPtr);

protected:
  std::shared_ptr<rclcpp_lifecycle::LifecycleNode> node_;

  PathMatchingDisplay display_;
  PathComparator comparator_;

  double prediction_time_horizon_ = 0;
  double maximal_research_radius_ = 0;
  double interpolation_window_length_ = 0;
  bool is_active_ = false;
  bool display_activated_ = false;

  std::string path_frame_id_;
  core::Duration odom_stamp_;
  core::Pose2D odom_pose_;
  core::Twist2D odom_twist_;

  std::shared_ptr<rclcpp::TimerBase> timer_;
  std::shared_ptr<tf2_ros::Buffer> tf_buffer_;
  std::unique_ptr<tf2_ros::TransformListener> tf_listener_;

  rclcpp::Subscription<Odometry>::SharedPtr odom_sub_;
  rclcpp_lifecycle::LifecyclePublisher<PathMatchingInfo2D>::SharedPtr match_pub_;
  rclcpp::Service<ResetSrv>::SharedPtr reset_srv_;
  std::shared_ptr<StampedPublisherBase<core::DiagnosticReport>> diagnostics_pub_;
};

}  // namespace romea::ros2


#endif  // ROMEA_PATH_MATCHING__PATH_MATCHING_BASE_HPP_
