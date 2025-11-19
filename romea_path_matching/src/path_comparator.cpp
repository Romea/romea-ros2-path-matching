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

#include "romea_path_matching/path_comparator.hpp"

#include <geometry_msgs/msg/pose.h>
#include <geometry_msgs/msg/transform_stamped.h>

#include <cmath>
#include <rclcpp/duration.hpp>
#include <rclcpp/logging.hpp>
#include <romea_core_path/Path2D.hpp>
#include <romea_core_path/PathMatching2D.hpp>
#include <romea_core_path/PathSection2D.hpp>
#include <romea_core_path/PathSectionMatching2D.hpp>
#include <tf2/utils.hpp>
#include <tf2_geometry_msgs/tf2_geometry_msgs/tf2_geometry_msgs.hpp>

#include "romea_path_matching/path_matching_base.hpp"

namespace romea::ros2
{

namespace
{
void toRomea(const geometry_msgs::msg::Pose & msg, core::Pose2D & pose_2d)
{
  pose_2d.position.x() = msg.position.x;
  pose_2d.position.y() = msg.position.y;
  pose_2d.yaw = tf2::getYaw(msg.orientation);
}

void convert_path_to_section(
  const nav_msgs::msg::Path & path,
  core::PathSection2D & section,
  const geometry_msgs::msg::TransformStamped & tf)
{
  for (const auto & pose : path.poses) {
    geometry_msgs::msg::Pose path_pose;
    tf2::doTransform(pose.pose, path_pose, tf);
    core::PathWayPoint2D wpt;
    wpt.position << path_pose.position.x, path_pose.position.y;
    section.addWayPoint(wpt);
  }
}

Eigen::Vector2d get_direction(const core::PathSection2D & section, size_t index)
{
  const auto & x_list = section.getX();
  const auto & y_list = section.getY();

  if (index > 0) {
    Eigen::Vector2d start(x_list[index - 1], y_list[index - 1]);
    Eigen::Vector2d end(x_list[index], y_list[index]);
    return end - start;
  }

  Eigen::Vector2d start(x_list[index], y_list[index]);
  Eigen::Vector2d end(x_list[index + 1], y_list[index + 1]);
  return end - start;
}

void offset_section(
  const core::PathSection2D & section,
  size_t point_index,
  double length,
  double path_offset,
  core::PathSection2D & result)
{
  if (point_index == section.size()) {
    return;
  }

  // get the current point and apply the offset in orthogonal direction of the displacement
  while (point_index < section.size() && result.getLength() < length) {
    Eigen::Vector2d pt{section.getX()[point_index], section.getY()[point_index]};
    Eigen::Vector2d orthoDir = get_direction(section, point_index).unitOrthogonal();
    pt += path_offset * orthoDir;
    result.addWayPoint({pt});

    ++point_index;
  }
}
}  // namespace

PathComparator::PathComparator(
  const PathMatchingBase * path_matching, rclcpp_lifecycle::LifecycleNode::SharedPtr node)
: path_matching_{path_matching}, node_{std::move(node)}
{
}

void PathComparator::init(std::shared_ptr<tf2_ros::Buffer> buffer)
{
  tf_buffer_ = std::move(buffer);

  using namespace std::placeholders;
  auto service_callback = std::bind(&PathComparator::service_callback_, this, _1, _2);
  service_ = node_->create_service<DivergenceSrv>("~/path_divergence", service_callback);
}

void PathComparator::service_callback_(
  DivergenceSrv::Request::SharedPtr req, DivergenceSrv::Response::SharedPtr res)
{
  auto opt_section = path_matching_->get_current_section();
  if (!opt_section || req->path.poses.empty()) {
    res->div = std::numeric_limits<double>::quiet_NaN();
    return;
  }

  const core::PathSection2D & section = *opt_section.value();

  geometry_msgs::msg::TransformStamped robot_to_path_tf;
  try {
    // get the last transform (no wait)
    robot_to_path_tf = tf_buffer_->lookupTransform(
      path_matching_->get_frame_id(), req->path.header.frame_id, rclcpp::Time{});
  } catch (const tf2::TransformException & e) {
    RCLCPP_WARN_STREAM(node_->get_logger(), "divergence service failed: " << e.what());
    res->div = std::numeric_limits<double>::quiet_NaN();
    return;
  }

  const auto & first_pose_msg = req->path.poses.front().pose;
  core::Pose2D first_pose;
  geometry_msgs::msg::Pose pose;
  tf2::doTransform(first_pose_msg, pose, robot_to_path_tf);
  toRomea(pose, first_pose);

  // find the closest point of the reference traj to the first point of the given traj
  auto opt_matched_point = core::match(section, first_pose, 1, 4, 4);

  if (!opt_matched_point) {
    RCLCPP_WARN(node_->get_logger(), "divergence service failed: point does not match");
    res->div = std::numeric_limits<double>::quiet_NaN();
    return;
  }

  const auto & matched_point = *opt_matched_point;
  core::PathSection2D target_section{0};
  core::PathSection2D ref_section{0};
  convert_path_to_section(req->path, target_section, robot_to_path_tf);
  offset_section(
    section, matched_point.curveIndex, target_section.getLength(), req->offset, ref_section);

  res->div = divergence(ref_section, target_section);
}

double PathComparator::divergence(
  const core::PathSection2D & ref, const core::PathSection2D & target)
{
  const auto & target_s_list = target.getCurvilinearAbscissa().data();
  const auto & target_x_list = target.getX();
  const auto & target_y_list = target.getY();
  const auto & ref_s_list = ref.getCurvilinearAbscissa().data();
  const auto & ref_x_list = ref.getX();
  const auto & ref_y_list = ref.getY();

  double sum = 0;
  double denom = 0;
  size_t ref_index = 0;

  for (size_t target_index = 0; target_index < target.size(); ++target_index) {
    Eigen::Vector2d target_pt{target_x_list[target_index], target_y_list[target_index]};
    double target_s = target_s_list[target_index];

    // advance in reference traj while its curvilinear abscissa is lower than the target point
    while (ref_index < ref.size() && ref_s_list[ref_index] < target_s) {
      ++ref_index;
    }
    if (ref_index >= ref.size()) {
      break;
    }

    Eigen::Vector2d ref_pt{ref_x_list[ref_index], ref_y_list[ref_index]};

    sum += target_s * (ref_pt - target_pt).norm();
    denom += target_s;
  }

  double res = denom > 0 ? sum / denom : 0;

  if (std::isnan(res)) {
    RCLCPP_WARN(node_->get_logger(), "divergence is NaN");
  }
  return res;
}

}  // namespace romea::ros2
