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

#ifndef ROMEA_PATH_MATCHING__PATH_COMPARATOR_HPP_
#define ROMEA_PATH_MATCHING__PATH_COMPARATOR_HPP_

// std
#include <memory>

// ros
#include <nav_msgs/msg/path.hpp>
#include "tf2_ros/buffer.h"
#include <rclcpp_lifecycle/lifecycle_node.hpp>

// romea
#include <romea_core_path/Path2D.hpp>
#include <romea_core_path/PathSection2D.hpp>
#include <romea_path_msgs/srv/path_divergence.hpp>

namespace romea::ros2
{

class PathMatchingBase;

struct PathComparator
{
  using SectionIterator = core::Path2D::Sections::const_iterator;
  using DivergenceSrv = romea_path_msgs::srv::PathDivergence;

public:
  PathComparator(
    const PathMatchingBase * path_matching, rclcpp_lifecycle::LifecycleNode::SharedPtr node);

  void init(std::shared_ptr<tf2_ros::Buffer> buffer);

  double divergence(const core::PathSection2D & ref, const core::PathSection2D & target);

private:
  void service_callback_(
    DivergenceSrv::Request::SharedPtr req, DivergenceSrv::Response::SharedPtr res);

private:
  const PathMatchingBase * path_matching_;
  rclcpp_lifecycle::LifecycleNode::SharedPtr node_;
  std::shared_ptr<tf2_ros::Buffer> tf_buffer_;
  rclcpp::Service<DivergenceSrv>::SharedPtr service_;
};

}  // namespace romea::ros2

#endif  // ROMEA_PATH_MATCHING__PATH_COMPARATOR_HPP_
