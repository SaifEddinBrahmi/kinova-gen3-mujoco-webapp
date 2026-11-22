#pragma once

#include <algorithm>
#include <cmath>
#include <vector>

inline double postureMaxError(const std::vector<std::vector<double>> & current,
                              const std::vector<std::vector<double>> & target,
                              const std::vector<size_t> & joints)
{
  double max_err = 0.0;
  for(const auto j : joints)
  {
    if(j >= current.size() || j >= target.size()) { continue; }
    const size_t nd = std::min(current[j].size(), target[j].size());
    for(size_t d = 0; d < nd; ++d)
    {
      max_err = std::max(max_err, std::abs(current[j][d] - target[j][d]));
    }
  }
  return max_err;
}
