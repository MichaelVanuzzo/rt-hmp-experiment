// Standard dependencies
#include <algorithm>
#include <limits>
#include <numeric>

// Internal dependencies
#include "rt_hmp_experiment/Buffer.h"
#include "rt_hmp_experiment/utils.h"

ral::Buffer::Buffer(const double& max_dt, const int& min_elements, rclcpp::Clock::SharedPtr clock)
  : max_dt_(max_dt), min_elements_(static_cast<unsigned int>(std::max(0, min_elements))), clk_(clock)
{
}

size_t ral::Buffer::size() const
{
  return buffer_.size();
}

bool ral::Buffer::empty() const
{
  return buffer_.empty();
}

void ral::Buffer::push_back(const std::pair<double, tf2::Vector3>& stamped_marker)
{
  buffer_.push_back(stamped_marker);
  eraseOldData();
}

tf2::Vector3 ral::Buffer::get_avg() const
{
  return avg_pair().second;
}

double ral::Buffer::get_std() const
{
  return std_dist();
}

void ral::Buffer::eraseOldData()
{
  double current_time = clk_->now().seconds();
  if (current_time < last_time_)
  {
    eraseUntilTime(last_time_ + 1024.0);
  }
  last_time_ = current_time;
  eraseUntilTime(clk_->now().seconds() - max_dt_);
}

void ral::Buffer::eraseUntilTime(const double& time)
{
  while (!buffer_.empty() && size() > min_elements_ && buffer_.front().first <= time)
  {
    buffer_.pop_front();
  }
}

std::pair<double, tf2::Vector3> ral::Buffer::avg_pair() const
{
  if (buffer_.empty())
  {
    return std::make_pair(std::numeric_limits<double>::quiet_NaN(),
                          tf2::Vector3(std::numeric_limits<double>::quiet_NaN(),
                                       std::numeric_limits<double>::quiet_NaN(),
                                       std::numeric_limits<double>::quiet_NaN()));
  }

  auto lambda{ [&](const auto& lhs, const auto& rhs) {
    return std::pair((lhs.first + rhs.first), (lhs.second + rhs.second));
  } };

  auto res{ std::accumulate(buffer_.begin(), buffer_.end(), std::pair(0., tf2::Vector3(0., 0., 0.)), lambda) };
  res.first /= static_cast<double>(size());
  res.second /= static_cast<double>(size());

  return res;
}

double ral::Buffer::std_dist() const
{
  if (buffer_.empty() || size() < min_elements_)
  {
    return std::numeric_limits<double>::max();
  }

  auto avg{ avg_pair() };

  std::vector<double> tmp_dists{};
  tmp_dists.reserve(size());

  for (const auto& [time, position] : buffer_)
  {
    tmp_dists.push_back(avg.second.distance(position));
  }

  return utils::std(tmp_dists);
}
