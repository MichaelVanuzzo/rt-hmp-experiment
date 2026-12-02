// Standard dependencies
#include <algorithm>
#include <cmath>
#include <limits>
#include <numeric>

// Internal dependencies
#include "rt_hmp_experiment/utils.h"

double ral::utils::avg(const std::vector<double>& vec)
{
  if (vec.empty())
  {
    return std::numeric_limits<double>::quiet_NaN();
  }
  return std::accumulate(vec.begin(), vec.end(), 0.) / static_cast<double>(vec.size());
}

double ral::utils::std(const std::vector<double>& vec)
{
  if (vec.empty())
  {
    return std::numeric_limits<double>::quiet_NaN();
  }
  auto sq_sum{ std::accumulate(vec.begin(), vec.end(), 0.,
                               [](double sq_sum, const double& val) { return sq_sum + std::pow(val, 2); }) };
  auto sq_avg{ sq_sum / static_cast<double>(vec.size()) };
  const double mean = avg(vec);

  return std::sqrt(std::max(0.0, sq_avg - mean * mean));
}
