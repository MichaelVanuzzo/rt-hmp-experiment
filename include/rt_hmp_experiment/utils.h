#ifndef rt_hmp_experiment_utils_h
#define rt_hmp_experiment_utils_h

// Standard dependencies
#include <vector>

// ROS dependencies
#include "tf2/LinearMath/Vector3.h"

namespace ral
{
namespace utils
{

double avg(const std::vector<double>& vec);
double std(const std::vector<double>& vec);

}  // namespace utils
}  // namespace ral

#endif
