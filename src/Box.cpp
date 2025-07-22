// ROS dependencies
#include <rclcpp/clock.hpp>

// Custom external packages dependencies
#include "skeletons/utils.h"

// Internal dependencies
#include "rt_hmp_experiment/Box.h"

bool ral::Box::contains(const tf2::Vector3& point) const
{
  auto x_in{ point.x() > std::min(bottom_left_corner.x(), top_right_corner.x()) &&
             point.x() < std::max(bottom_left_corner.x(), top_right_corner.x()) };
  auto y_in{ point.y() > std::min(bottom_left_corner.y(), top_right_corner.y()) &&
             point.y() < std::max(bottom_left_corner.y(), top_right_corner.y()) };
  auto z_in{ point.z() > std::min(bottom_left_corner.z(), top_right_corner.z()) &&
             point.z() < std::max(bottom_left_corner.z(), top_right_corner.z()) };

  return (x_in && y_in && z_in);
}

void ral::Box::addToMarkerArray(visualization_msgs::msg::MarkerArray& msg, const bool& selected, const bool& is_trigger,
                                const bool& reach_box_called) const
{
  visualization_msgs::msg::Marker m{};

  m.header.frame_id = frame_id;
  m.ns = is_trigger ? "trigger_boxes" : "boxes";  // Different namespace for trigger boxes
  m.action = visualization_msgs::msg::Marker::ADD;
  m.pose.orientation.w = 1.;
  m.lifetime = rclcpp::Duration::from_seconds(100);
  m.type = visualization_msgs::msg::Marker::LINE_LIST;
  m.scale.x = 0.01;
  m.points.resize(2);

  auto clk{ rclcpp::Clock() };
  m.header.stamp = clk.now();
  if (!msg.markers.empty())
  {
    m.id = ++msg.markers.back().id;
  }
  else
  {
    m.id = 100;  // Start IDs from 100 to avoid conflicts with other markers
  }

  m.color.a = 1;
  if (is_trigger)
  {
    if (selected)
    {
      m.color.g = 1;    // Green for selected trigger boxes
      m.color.b = 0.5;  // Add blue tint to distinguish
    }
    else
    {
      m.color.b = 1;    // Blue for non-selected trigger boxes
      m.color.g = 0.5;  // Add green tint to distinguish
    }
    if (reach_box_called)
    {
      m.color.r = 0.8;  // Red for boxes that have been reached
    }
    else
    {
      m.color.r = 0;  // No red for non-reached boxes
    }
  }
  else
  {
    if (selected)
    {
      m.color.g = 1;  // Green for selected boxes
      m.color.b = 0;
    }
    else
    {
      m.color.b = 1;  // Blue for non-selected boxes
      m.color.g = 0;
    }
  }

  std::vector<geometry_msgs::msg::Point> box_vertices{};
  box_vertices.reserve(8);
  box_vertices.push_back(
      hiros::skeletons::utils::toPointMsg({ bottom_left_corner.x(), bottom_left_corner.y(), bottom_left_corner.z() }));
  box_vertices.push_back(
      hiros::skeletons::utils::toPointMsg({ top_right_corner.x(), bottom_left_corner.y(), bottom_left_corner.z() }));
  box_vertices.push_back(
      hiros::skeletons::utils::toPointMsg({ top_right_corner.x(), top_right_corner.y(), bottom_left_corner.z() }));
  box_vertices.push_back(
      hiros::skeletons::utils::toPointMsg({ bottom_left_corner.x(), top_right_corner.y(), bottom_left_corner.z() }));
  box_vertices.push_back(
      hiros::skeletons::utils::toPointMsg({ bottom_left_corner.x(), bottom_left_corner.y(), top_right_corner.z() }));
  box_vertices.push_back(
      hiros::skeletons::utils::toPointMsg({ top_right_corner.x(), bottom_left_corner.y(), top_right_corner.z() }));
  box_vertices.push_back(
      hiros::skeletons::utils::toPointMsg({ top_right_corner.x(), top_right_corner.y(), top_right_corner.z() }));
  box_vertices.push_back(
      hiros::skeletons::utils::toPointMsg({ bottom_left_corner.x(), top_right_corner.y(), top_right_corner.z() }));

  for (auto i{ 0u }; i < 4; ++i)
  {
    ++m.id;
    m.points[0] = box_vertices[i];
    m.points[1] = box_vertices[(i + 1) % 4];
    msg.markers.push_back(m);

    ++m.id;
    m.points[0] = box_vertices[4 + i];
    m.points[1] = box_vertices[4 + (i + 1) % 4];
    msg.markers.push_back(m);

    ++m.id;
    m.points[0] = box_vertices[i];
    m.points[1] = box_vertices[i + 4];
    msg.markers.push_back(m);
  }
}
