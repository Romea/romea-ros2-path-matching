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

#include <cmath>
#include <geometry_msgs/msg/pose.h>
#include <rclcpp/duration.hpp>
#include <tf2/utils.hpp>

#include <romea_core_path/Path2D.hpp>
#include <romea_core_path/PathMatching2D.hpp>
#include <geometry_msgs/msg/transform_stamped.h>

#include "romea_path_matching/path_matching_base.hpp"
#include "romea_path_matching/path_comparator.hpp"

namespace romea::ros2
{

namespace
{
  void toRomea(geometry_msgs::msg::Pose const & msg, core::Pose2D & pose_2d)
  {
    pose_2d.position.x() = msg.position.x;
    pose_2d.position.y() = msg.position.y;
    pose_2d.yaw = tf2::getYaw(msg.orientation);
  }
}


PathComparator::PathComparator(PathMatchingBase const * path_matching):
  path_matching_{path_matching}
{
}


void PathComparator::init(
    rclcpp_lifecycle::LifecycleNode::SharedPtr node, std::shared_ptr<tf2_ros::Buffer> buffer)
{
  tf_buffer_ = buffer;

  using namespace std::placeholders;
  auto service_callback = std::bind(&PathComparator::service_callback_, this, _1, _2);
  service_ = node->create_service<DivergenceSrv>("~/path_divergence", service_callback);
}


bool PathComparator::service_callback_(DivergenceSrv::Request & req, DivergenceSrv::Response & res)
{
  auto section_index = path_matching_.getCurrentSectionIndex();
  Path2D const & path = path_matching_.getPath();
  if(section_index >= path.size()) return false;
  if(req.path.poses.empty()) return false;

  romea::Pose2D first_pose;
  geometry_msgs::TransformStamped robot_to_path_tf;
  try {
    robot_to_path_tf = tf_buffer_.lookupTransform(
      path_matching_.getFrame(), req.path.header.frame_id, ros::Time());
  }
  catch(tf::TransformException const & e) {
    ROS_WARN_STREAM("divergence service failed: " << e.what());
    return false;
  }

  auto const & first_pose_msg = req.path.poses.front().pose;
  geometry_msgs::Pose pose;
  tf2::doTransform(first_pose_msg, pose, robot_to_path_tf);
  toRomea(pose, first_pose);

  // find the closest point of the reference traj to the first point of the given traj
  boost::optional<PathMatchedPoint2D> opt_matched_point;
  for(; section_index < path.size(); ++section_index)
  {
    auto const & section = path.getSection(section_index);
    opt_matched_point = match(section, first_pose, 1, 4, 4);
    if(opt_matched_point) break;
  }

  if(opt_matched_point)
  {
    auto const & matched_point = *opt_matched_point;
    PathSection2D target_section{0};
    PathSection2D ref_section{0};
    convertPathToSection(req.path, target_section, robot_to_path_tf);
    makeOffsetSection(
      path,
      section_index,
      matched_point.curveIndex,
      target_section.getLength(),
      req.offset,
      ref_section);

    res.div = divergence(ref_section, target_section);

    return true;
  }
  return false;
}


void PathComparator::convertPathToSection(
  nav_msgs::Path const & path,
  PathSection2D & section,
  geometry_msgs::TransformStamped const & tf)
{
  for(auto const & pose : path.poses)
  {
    geometry_msgs::Pose path_pose;
    tf2::doTransform(pose.pose, path_pose, tf);
    PathWayPoint2D wpt;
    wpt.position << path_pose.position.x, path_pose.position.y;
    section.addWayPoint(wpt);
  }
}

double PathComparator::divergence(PathSection2D const & ref, PathSection2D const & target)
{
  auto const & target_s_list = target.getCurvilinearAbscissa().data();
  auto const & target_x_list = target.getX();
  auto const & target_y_list = target.getY();
  auto const & ref_s_list = ref.getCurvilinearAbscissa().data();
  auto const & ref_x_list = ref.getX();
  auto const & ref_y_list = ref.getY();

  double sum = 0;
  double denom = 0;
  size_t ref_index = 0;

  for(size_t target_index = 0; target_index < target.size(); ++target_index)
  {
    Eigen::Vector2d target_pt{target_x_list[target_index],target_y_list[target_index]};
    double target_s = target_s_list[target_index];

    // advance in reference traj while its curvilinear abscissa is lower than the target point
    while(ref_index < ref.size() && ref_s_list[ref_index] < target_s)
    {
      ++ref_index;
    }
    if(ref_index >= ref.size())
    {
      break;
    }

    Eigen::Vector2d ref_pt{ref_x_list[ref_index], ref_y_list[ref_index]};

    sum += target_s * (ref_pt - target_pt).norm();
    denom += target_s;
  }

#ifdef GRAPHIC_DEBUG
  namespace plt = matplotlibcpp;
  plt::plot(ref.getX(), ref.getY(), ".-");
  plt::plot(target.getX(), target.getY(), ".-");
  plt::axis("equal");
  plt::margins(.1);
  plt::grid(true);
  plt::show();
#endif

  double res = denom > 0 ? sum / denom : 0;

  if(std::isnan(res)) {
    ROS_WARN("divergence is NaN");
  }
  return res;
}


Eigen::Vector2d PathComparator::getDirection(PathSection2D const & section, size_t index)
{
  auto const & x_list = section.getX();
  auto const & y_list = section.getY();

  if(index > 0)
  {
    Eigen::Vector2d start(x_list[index-1], y_list[index-1]);
    Eigen::Vector2d end(x_list[index], y_list[index]);
    return end - start;
  }

  Eigen::Vector2d start(x_list[index], y_list[index]);
  Eigen::Vector2d end(x_list[index+1], y_list[index+1]);
  return end - start;
}


void PathComparator::makeOffsetSection(
  Path2D const & path,
  size_t section_index,
  size_t point_index,
  double length,
  double path_offset,
  PathSection2D & result)
{
  if(section_index == path.size() || point_index == path.getSection(section_index).size())
  {
    return;
  }

  while(section_index < path.size() && result.getLength() < length)
  {
    PathSection2D const & section = path.getSection(section_index);

    // if it reaches the end of the section then go the next section
    if(point_index == section.size())
    {
      point_index = 0;
      ++section_index;
      continue;
    }

    // get the current point and apply the offset in orthogonal direction of the displacement
    Eigen::Vector2d pt{section.getX()[point_index], section.getY()[point_index]};
    Eigen::Vector2d orthoDir = getDirection(section, point_index).unitOrthogonal();
    pt += path_offset * orthoDir;
    result.addWayPoint({pt});

    ++point_index;
  }
}

} // romea::ros2
