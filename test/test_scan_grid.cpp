#include <gtest/gtest.h>

#include <algorithm>
#include <cmath>
#include <limits>
#include <vector>

#include "rf2o_laser_odometry/scan_grid.hpp"

namespace {
constexpr float tau = 6.283185307179586f;

TEST(ScanGrid, BothDirectionsMatchTheSameBearingsAtDifferentWidths)
{
  for (const int n : {503, 504, 505, 506}) {
    for (const bool clockwise : {false, true}) {
      float lo = clockwise ? tau : 0.f;
      float hi = clockwise ? 0.f : tau;
      float step = (hi - lo) / (n - 1);
      std::vector<float> ranges(n);
      for (int i = 0; i < n; ++i) {
        ranges[i] = 3.f + std::sin(lo + step * i);
      }
      ASSERT_TRUE(rf2o::normalizeFullCircle(ranges, lo, hi, step, .02f, 25.f));
      ASSERT_EQ(ranges.size(), 512u);
      EXPECT_FLOAT_EQ(lo, -hi);
      EXPECT_FLOAT_EQ(step, tau / 512);
      for (int i = 0; i < 512; ++i) {
        EXPECT_NEAR(ranges[i], 3.f + std::sin(lo + step * i), .0001f);
      }
    }
  }
}

TEST(ScanGrid, DoesNotInterpolateAcrossHolesOrDepthEdges)
{
  float lo = 0.f, hi = tau, step = tau / 500;
  std::vector<float> ranges(501, 2.f);
  std::fill(ranges.begin() + 100, ranges.begin() + 160,
            std::numeric_limits<float>::quiet_NaN());
  std::fill(ranges.begin() + 270, ranges.end(), 6.f);
  ASSERT_TRUE(rf2o::normalizeFullCircle(ranges, lo, hi, step, .02f, 25.f));
  EXPECT_GT(std::count(ranges.begin(), ranges.end(), 0.f), 50);
  for (float r : ranges) {
    EXPECT_TRUE(r == 0.f || r == 2.f || r == 6.f);
  }
}

TEST(ScanGrid, RejectsMalformedAndSparseScansWithoutReplacingInput)
{
  float lo = 0.f, hi = tau, step = tau / 500;
  std::vector<float> ranges(501, 0.f);
  auto convert = [&]() {
    return rf2o::normalizeFullCircle(ranges, lo, hi, step, .02f, 25.f);
  };
  EXPECT_FALSE(convert());
  EXPECT_EQ(ranges.size(), 501u);
  EXPECT_EQ(lo, 0.f);
  ranges.assign(501, 2.f);
  step /= 2;
  hi /= 2;
  EXPECT_FALSE(convert());
  hi = tau;
  step = -tau / 500;
  EXPECT_FALSE(convert());
  step = std::numeric_limits<float>::quiet_NaN();
  EXPECT_FALSE(convert());
  ranges.clear();
  EXPECT_FALSE(convert());
}
}  // namespace
