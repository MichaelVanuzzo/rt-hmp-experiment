// Standard dependencies
#include <numeric>

// Internal dependencies
#include "rt_hmp_experiment/utils.h"

double ral::utils::avg(const std::vector<double>& vec)
{
  return std::accumulate(vec.begin(), vec.end(), 0.) / vec.size();
}

double ral::utils::std(const std::vector<double>& vec)
{
  auto sq_sum{ std::accumulate(vec.begin(), vec.end(), 0.,
                               [](double sq_sum, const double& val) { return sq_sum + std::pow(val, 2); }) };
  auto sq_avg{ sq_sum / vec.size() };

  return std::sqrt(sq_avg - std::pow(avg(vec), 2));
}
