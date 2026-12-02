#ifndef rt_hmp_experiment_BufferHMP_h
#define rt_hmp_experiment_BufferHMP_h

// Standard dependencies
#include <map>
#include <vector>

// ROS dependencies
#include <tf2/LinearMath/Vector3.h>

#include <rclcpp/clock.hpp>

namespace ral
{

class BufferHMP
{
public:
  BufferHMP(const int& num_frames, const int& framerate, const double& prediction_horizon_, const double& max_dt,
            rclcpp::Clock::SharedPtr clock, bool enable_aggregation = true);

  size_t size() const;
  bool empty() const;

  tf2::Vector3 get_avg() const;
  double get_std() const;

  void insertData(const double& current_timestamp, std::vector<tf2::Vector3>& seq_positions);

private:
  const unsigned int num_frames_{};
  const int framerate_{};
  double prediction_horizon_{};
  double max_dt_{};
  rclcpp::Clock::SharedPtr clk_;
  bool enable_aggregation_{ true };

  double frame_time_{ 0.0 };
  double last_time_{ 0.0 };

  std::map<double, std::pair<tf2::Vector3, double>> buffer_map_{};

  void eraseOldData();
  void eraseUntilTime(const double& time);

  tf2::Vector3 weighted_avg() const;
  double std_dist() const;
};

}  // namespace ral

#endif
