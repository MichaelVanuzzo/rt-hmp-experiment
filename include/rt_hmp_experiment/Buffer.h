#ifndef rt_hmp_experiment_Buffer_h
#define rt_hmp_experiment_Buffer_h

// Standard dependencies
#include <deque>

// ROS dependencies
#include <tf2/LinearMath/Vector3.h>

#include <rclcpp/clock.hpp>

namespace ral
{

class Buffer
{
public:
  Buffer(const double& max_dt, const int& min_elements, rclcpp::Clock::SharedPtr clock);

  size_t size() const;
  bool empty() const;

  void push_back(const std::pair<double, tf2::Vector3>& stamped_marker);

  tf2::Vector3 get_avg() const;
  double get_std() const;

private:
  const double max_dt_{};
  const unsigned int min_elements_{};
  rclcpp::Clock::SharedPtr clk_;

  double last_time_{ 0.0 };

  std::deque<std::pair<double, tf2::Vector3>> buffer_{};

  void eraseOldData();
  void eraseUntilTime(const double& time);

  std::pair<double, tf2::Vector3> avg_pair() const;
  double std_dist() const;
};

}  // namespace ral

#endif
