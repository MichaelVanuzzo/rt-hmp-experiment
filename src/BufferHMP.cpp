// Standard dependencies
#include <numeric>
#include <limits>

#include <iostream>

// Internal dependencies
#include "rt_hmp_experiment/BufferHMP.h"
#include "rt_hmp_experiment/utils.h"

ral::BufferHMP::BufferHMP(const int& num_frames, const int& framerate, const double& prediction_horizon_,
                          const double& max_dt, rclcpp::Clock::SharedPtr clock)
  : num_frames_(num_frames)
  , framerate_(framerate)
  , prediction_horizon_(prediction_horizon_)
  , max_dt_(max_dt)
  , clk_(clock)
{
  if (num_frames <= 0 || framerate <= 0)
  {
    throw std::invalid_argument("num_frames and framerate must be positive integers.");
  }

  frame_time_ = 1.0 / framerate;  // Frame time in seconds
}

size_t ral::BufferHMP::size() const
{
  return buffer_map_.size();
}

bool ral::BufferHMP::empty() const
{
  return buffer_map_.empty();
}

tf2::Vector3 ral::BufferHMP::get_avg() const
{
  return weighted_avg();
}

double ral::BufferHMP::get_std() const
{
  return std_dist();
}

void ral::BufferHMP::insertData(const double& current_timestamp, std::vector<tf2::Vector3>& seq_positions)
{
  if (seq_positions.empty())
  {
    throw std::invalid_argument("seq_positions cannot be empty.");
  }
  if (seq_positions.size() != num_frames_)
  {
    throw std::invalid_argument("seq_positions size must match num_frames.");
  }

  for (size_t idx = 0; idx < seq_positions.size(); ++idx)
  {
    if (std::isnan(seq_positions[idx].x()) || std::isnan(seq_positions[idx].y()) || std::isnan(seq_positions[idx].z()))
    {
      throw std::invalid_argument("seq_positions contains NaN values.");
    }

    std::cout << clk_->now().seconds() << " Inserting data for timestamp: " << current_timestamp
              << " plus: " << (idx + 1) * frame_time_ << std::endl;

    buffer_map_[current_timestamp + (idx + 1) * frame_time_] = std::make_pair(seq_positions[idx], 1.0 / (idx + 1));
  }

  eraseOldData();  // Clean up old data
}

void ral::BufferHMP::eraseOldData()
{
  double current_time = clk_->now().seconds();
  if (current_time < last_time_)
  {
    eraseUntilTime(last_time_ + 1024.0);
  }
  last_time_ = current_time;

  eraseUntilTime(clk_->now().seconds() + prediction_horizon_ - max_dt_);
}

void ral::BufferHMP::eraseUntilTime(const double& time)
{
  while (!buffer_map_.empty() && buffer_map_.begin()->first <= time)
  {
    buffer_map_.erase(buffer_map_.begin());
  }
}

tf2::Vector3 ral::BufferHMP::weighted_avg() const
{
  if (buffer_map_.empty())
  {
    return tf2::Vector3(std::numeric_limits<double>::quiet_NaN(), 
                        std::numeric_limits<double>::quiet_NaN(), 
                        std::numeric_limits<double>::quiet_NaN());
  }

  tf2::Vector3 weighted_sum(0.0, 0.0, 0.0);
  double total_weight = 0.0;

  for (const auto& [time, position_pair] : buffer_map_)
  {
    if (time < (clk_->now().seconds() + prediction_horizon_ + max_dt_))
    {
      weighted_sum += position_pair.first * position_pair.second;
      total_weight += position_pair.second;
    }
  }

  if (total_weight == 0.0)
  {
    return tf2::Vector3(std::numeric_limits<double>::quiet_NaN(), 
                        std::numeric_limits<double>::quiet_NaN(), 
                        std::numeric_limits<double>::quiet_NaN());
  }

  return weighted_sum / total_weight;
}

double ral::BufferHMP::std_dist() const
{
  if (buffer_map_.empty())
  {
    return std::numeric_limits<double>::quiet_NaN();
  }

  auto avg = weighted_avg();
  
  // Check if average is NaN
  if (std::isnan(avg.x()) || std::isnan(avg.y()) || std::isnan(avg.z()))
  {
    return std::numeric_limits<double>::quiet_NaN();
  }

  double weighted_sum_sq_diff = 0.0;
  double total_weight = 0.0;

  for (const auto& [time, position_pair] : buffer_map_)
  {
    if (time < (clk_->now().seconds() + prediction_horizon_ + max_dt_))
    {
      double distance = avg.distance(position_pair.first);
      double weight = position_pair.second;

      weighted_sum_sq_diff += weight * distance * distance;
      total_weight += weight;
    }
  }

  if (total_weight == 0.0)
  {
    return std::numeric_limits<double>::quiet_NaN();
  }

  return std::sqrt(weighted_sum_sq_diff / total_weight);
}
