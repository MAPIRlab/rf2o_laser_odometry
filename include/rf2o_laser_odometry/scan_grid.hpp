#pragma once

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <vector>

namespace rf2o {
// RF2O uses a fixed number of samples symmetric about the sensor's x axis.
// LD06 delivers variable-width, inclusive [0, 2*pi] scans. Keep /scan untouched.
inline bool normalizeFullCircle(std::vector<float> &ranges_in, float &angle_min,
                                float &angle_max, float &angle_increment,
                                float range_min, float range_max)
{
  constexpr std::size_t bins = 512;
  constexpr double pi = 3.141592653589793;
  const double increment = std::abs(angle_increment);
  const bool clockwise = angle_increment < 0.f;
  const double origin = clockwise ? angle_max : angle_min;
  if (ranges_in.size() < 64 || !std::isfinite(angle_min) ||
      !std::isfinite(angle_max) || !std::isfinite(increment) ||
      std::abs((ranges_in.size()-1)*increment - 2*pi) > 0.05 ||
      std::abs(angle_min+(ranges_in.size()-1)*double(angle_increment)
               - angle_max) > 0.05)
    return false;
  // Look up both input directions in increasing bearing order.
  // Reverse the lookup only, keeping the first-ray header for ROS and dt.
  auto at = [&](std::size_t index) {
    return ranges_in[clockwise ? ranges_in.size()-1-index : index];
  };
  const double step = 2*pi/bins;
  const double start = -pi + step/2;
  std::vector<float> ranges(bins, 0.f);
  auto valid = [&](float r) {
    return std::isfinite(r) && r >= range_min && r <= range_max && r > 0;
  };
  std::size_t count = 0;
  for (std::size_t i = 0; i < bins; ++i) {
    double angle = std::fmod(start + step*i - origin, 2*pi);
    if (angle < 0) angle += 2*pi;
    const double x = std::min(angle/increment, double(ranges_in.size()-1));
    const std::size_t j = static_cast<std::size_t>(x);
    const float a = at(j), b = at(std::min(j+1, ranges_in.size()-1));
    const float fraction = x-j;
    // Interpolate on smooth surfaces only. Do not bridge a depth edge or a hole.
    const float r = valid(a) && valid(b) && std::abs(a-b) < 0.15f
        ? a + fraction*(b-a) : (fraction < .5f ? a : b);
    if (valid(r)) { ranges[i] = r; ++count; }
  }
  if (count < 32) return false;
  angle_min = start;
  angle_max = -start;
  angle_increment = step;
  ranges_in.swap(ranges);
  return true;
}
}  // namespace rf2o
