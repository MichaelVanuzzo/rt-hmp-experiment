#ifndef rt_hmp_experiment_Box_h
#define rt_hmp_experiment_Box_h

// Standard dependencies
#include <limits>

// ROS dependencies
#include <tf2/LinearMath/Vector3.h>

#include <visualization_msgs/msg/marker_array.hpp>

namespace ral
{

struct Box
{
  int id{ -1 };
  std::string frame_id{ "" };

  tf2::Vector3 bottom_left_corner{ std::numeric_limits<double>::quiet_NaN(), std::numeric_limits<double>::quiet_NaN(),
                                   std::numeric_limits<double>::quiet_NaN() };
  tf2::Vector3 top_right_corner{ std::numeric_limits<double>::quiet_NaN(), std::numeric_limits<double>::quiet_NaN(),
                                 std::numeric_limits<double>::quiet_NaN() };

  bool contains(const tf2::Vector3& point) const;
  void addToMarkerArray(visualization_msgs::msg::MarkerArray& msg, const bool& selected, const bool& is_trigger = false,
                        const bool& reach_box_called = false) const;
};

}  // namespace ral

#endif
