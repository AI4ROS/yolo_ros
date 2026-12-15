// Copyright (C) 2026 Miguel Ángel González Santamarta
//
// Permission is hereby granted, free of charge, to any person obtaining a copy
// of this software and associated documentation files (the "Software"), to deal
// in the Software without restriction, including without limitation the rights
// to use, copy, modify, merge, publish, distribute, sublicense, and/or sell
// copies of the Software, and to permit persons to whom the Software is
// furnished to do so, subject to the following conditions:
//
// The above copyright notice and this permission notice shall be included in
// all copies or substantial portions of the Software.
//
// THE SOFTWARE IS PROVIDED "AS IS", WITHOUT WARRANTY OF ANY KIND, EXPRESS OR
// IMPLIED, INCLUDING BUT NOT LIMITED TO THE WARRANTIES OF MERCHANTABILITY,
// FITNESS FOR A PARTICULAR PURPOSE AND NONINFRINGEMENT. IN NO EVENT SHALL THE
// AUTHORS OR COPYRIGHT HOLDERS BE LIABLE FOR ANY CLAIM, DAMAGES OR OTHER
// LIABILITY, WHETHER IN AN ACTION OF CONTRACT, TORT OR OTHERWISE, ARISING FROM,
// OUT OF OR IN CONNECTION WITH THE SOFTWARE OR THE USE OR OTHER DEALINGS IN THE
// SOFTWARE.

#include <gtest/gtest.h>

#include <cstddef>
#include <vector>

#include "yolo_ros/3d/object_isolation.hpp"

namespace yolo_ros::depth {
namespace {

IsolationPoint p(double x, double y, double z) { return {x, y, z}; }

TEST(Isolation, DisabledReturnsUnitWeights) {
  IsolationParams params; // enable = false
  std::vector<IsolationPoint> points = {p(0, 0, 2.0), p(0, 0, 2.1)};
  const std::vector<int> xs = {10, 11}, ys = {10, 11};
  const std::vector<size_t> seeds = {0, 1};
  const std::vector<double> sw = {1.0, 1.0};
  const auto r = compute_isolation_weights(points, xs, ys, 10, 10, 20, 20, 0.0,
                                           seeds, sw, 1, params);
  ASSERT_EQ(r.weights.size(), 2u);
  EXPECT_DOUBLE_EQ(r.weights[0], 1.0);
  EXPECT_DOUBLE_EQ(r.weights[1], 1.0);
  EXPECT_FALSE(r.used_isolation);
}

TEST(Isolation, SoftKeepsInBandPoints) {
  IsolationParams params;
  params.enable = true;
  params.method = "soft";
  params.confidence = 0.01;
  params.min_points = 1;
  // z0 = 2.0, band = max(0.40, 0.20 * 2.0) = 0.40, outer = 0.60.
  std::vector<IsolationPoint> points = {p(0, 0, 2.0), p(0, 0, 2.0),
                                        p(0, 0, 2.0), p(0, 0, 2.3)};
  const std::vector<int> xs = {10, 11, 12, 13}, ys = {10, 10, 10, 10};
  const std::vector<size_t> seeds = {0, 1, 2};
  const std::vector<double> sw = {1.0, 1.0, 1.0, 1.0};
  const auto r = compute_isolation_weights(points, xs, ys, 11, 10, 20, 20, 0.0,
                                           seeds, sw, 1, params);
  EXPECT_DOUBLE_EQ(r.weights[0], 1.0);
  EXPECT_DOUBLE_EQ(r.weights[3], 1.0);
  EXPECT_TRUE(r.used_isolation);
}

TEST(Isolation, SoftRampsAtOuterBand) {
  IsolationParams params;
  params.enable = true;
  params.method = "soft";
  params.confidence = 0.01;
  params.min_points = 1;
  // |2.5 - 2.0| = 0.5; ramp = (0.60 - 0.50) / 0.20 = 0.5.
  std::vector<IsolationPoint> points = {p(0, 0, 2.0), p(0, 0, 2.0),
                                        p(0, 0, 2.0), p(0, 0, 2.5)};
  const std::vector<int> xs = {10, 11, 12, 13}, ys = {10, 10, 10, 10};
  const std::vector<size_t> seeds = {0, 1, 2};
  const std::vector<double> sw = {1.0, 1.0, 1.0, 1.0};
  const auto r = compute_isolation_weights(points, xs, ys, 11, 10, 20, 20, 0.0,
                                           seeds, sw, 1, params);
  EXPECT_NEAR(r.weights[3], 0.5, 1e-9);
}

TEST(Isolation, AdaptiveBandScalesWithDepth) {
  IsolationParams params;
  params.enable = true;
  params.method = "soft";
  params.confidence = 0.01;
  params.min_points = 1;
  // z0 = 4.0 -> band = max(0.40, 0.80) = 0.80, outer = 1.20.
  std::vector<IsolationPoint> points = {p(0, 0, 4.0), p(0, 0, 4.0),
                                        p(0, 0, 4.0), p(0, 0, 4.9),
                                        p(0, 0, 5.3), p(0, 0, 5.5)};
  const std::vector<int> xs = {10, 11, 12, 13, 14, 15};
  const std::vector<int> ys = {10, 10, 10, 10, 10, 10};
  const std::vector<size_t> seeds = {0, 1, 2};
  const std::vector<double> sw(6, 1.0);
  const auto r = compute_isolation_weights(points, xs, ys, 11, 10, 20, 20, 0.0,
                                           seeds, sw, 1, params);
  EXPECT_NEAR(r.weights[3], 0.75, 1e-9); // (1.20 - 0.90) / 0.40
  EXPECT_DOUBLE_EQ(r.weights[4], 0.0);   // 1.3 > 1.2
  EXPECT_DOUBLE_EQ(r.weights[5], 0.0);   // 1.5 > 1.2
}

TEST(Isolation, GateBlendsToBaselineForLowFraction) {
  IsolationParams params;
  params.enable = true;
  params.method = "soft";
  params.confidence = 0.25;
  // 4 object points at 2.0 (seeds) + 396 background points at 3.0.
  std::vector<IsolationPoint> points;
  std::vector<int> xs, ys;
  std::vector<size_t> seeds;
  for (int i = 0; i < 4; ++i) {
    points.push_back(p(0, 0, 2.0));
    xs.push_back(48 + i);
    ys.push_back(50);
    seeds.push_back(i);
  }
  for (int i = 0; i < 396; ++i) {
    points.push_back(p(0, 0, 3.0));
    xs.push_back(i % 20);
    ys.push_back(i / 20);
  }
  const std::vector<double> sw(points.size(), 1.0);
  const auto r = compute_isolation_weights(points, xs, ys, 50, 50, 100, 100,
                                           0.0, seeds, sw, 1, params);
  // retained_fraction = 4 / 400 = 0.01 -> g = 0.01 / 0.25 = 0.04.
  EXPECT_NEAR(r.weights[4], 0.96, 1e-9);
  EXPECT_FALSE(r.used_isolation);
}

TEST(Isolation, BelowMinPointsFallsBack) {
  IsolationParams params;
  params.enable = true;
  params.min_points = 20;
  std::vector<IsolationPoint> points(10, p(0, 0, 2.0));
  const std::vector<int> xs(10, 50), ys(10, 50);
  const std::vector<size_t> seeds = {0, 1};
  const std::vector<double> sw(10, 1.0);
  const auto r = compute_isolation_weights(points, xs, ys, 50, 50, 40, 40, 0.0,
                                           seeds, sw, 1, params);
  ASSERT_EQ(r.weights.size(), 10u);
  for (const double w : r.weights) {
    EXPECT_DOUBLE_EQ(w, 1.0);
  }
  EXPECT_FALSE(r.used_isolation);
}

TEST(Isolation, EuclideanKeepsStrideTwoLatticeConnected) {
  IsolationParams params;
  params.enable = true;
  params.method = "euclidean";
  params.confidence = 0.01;
  params.min_points = 1;
  // 5x5 lattice sampled every 2 px; stride = 2 must connect it.
  std::vector<IsolationPoint> points;
  std::vector<int> xs, ys;
  std::vector<size_t> seeds;
  for (int gy = 0; gy < 5; ++gy) {
    for (int gx = 0; gx < 5; ++gx) {
      points.push_back({0, 0, 2.0});
      xs.push_back(10 + 2 * gx);
      ys.push_back(10 + 2 * gy);
      seeds.push_back(points.size() - 1);
    }
  }
  const std::vector<double> sw(points.size(), 1.0);
  const auto r = compute_isolation_weights(points, xs, ys, 14, 14, 20, 20, 0.0,
                                           seeds, sw, 2, params);
  for (const double w : r.weights) {
    EXPECT_DOUBLE_EQ(w, 1.0);
  }
  EXPECT_TRUE(r.used_isolation);
}

TEST(Isolation, EuclideanSelectsSeededComponent) {
  IsolationParams params;
  params.enable = true;
  params.method = "euclidean";
  params.confidence = 0.01;
  params.min_points = 1;
  std::vector<IsolationPoint> points;
  std::vector<int> xs, ys;
  std::vector<size_t> seeds;
  // Blob A around x=10..13, blob B around x=40..43; both at 2 m.
  for (int i = 0; i < 16; ++i) {
    points.push_back({0, 0, 2.0});
    xs.push_back(10 + (i % 4));
    ys.push_back(10 + (i / 4));
    seeds.push_back(i);
  }
  for (int i = 0; i < 16; ++i) {
    points.push_back({0, 0, 2.0});
    xs.push_back(40 + (i % 4));
    ys.push_back(10 + (i / 4));
  }
  const std::vector<double> sw(points.size(), 1.0);
  const auto r = compute_isolation_weights(points, xs, ys, 11, 11, 60, 20, 0.0,
                                           seeds, sw, 1, params);
  for (size_t i = 0; i < 16; ++i) EXPECT_DOUBLE_EQ(r.weights[i], 1.0);
  for (size_t i = 16; i < 32; ++i) EXPECT_DOUBLE_EQ(r.weights[i], 0.0);
}

TEST(Isolation, EuclideanExcludesOutOfBandBackground) {
  IsolationParams params;
  params.enable = true;
  params.method = "euclidean";
  params.confidence = 0.01;
  params.min_points = 1;
  std::vector<IsolationPoint> points = {
      {0, 0, 2.0}, {0, 0, 2.0}, {0, 0, 2.0}, {0, 0, 3.0}};
  const std::vector<int> xs = {10, 11, 12, 13}, ys = {10, 10, 10, 10};
  const std::vector<size_t> seeds = {0, 1, 2};
  const std::vector<double> sw = {1.0, 1.0, 1.0, 1.0};
  const auto r = compute_isolation_weights(points, xs, ys, 11, 10, 20, 20, 0.0,
                                           seeds, sw, 1, params);
  EXPECT_DOUBLE_EQ(r.weights[0], 1.0);
  EXPECT_DOUBLE_EQ(r.weights[3], 0.0);
}

TEST(Isolation, DbscanSelectsSeededCluster) {
  IsolationParams params;
  params.enable = true;
  params.method = "dbscan";
  params.confidence = 0.01;
  params.min_points = 1;
  params.dbscan_min_samples = 4;
  std::vector<IsolationPoint> points;
  std::vector<int> xs, ys;
  std::vector<size_t> seeds;
  // Dense blob A at x ~ 0.0, blob B at x ~ 0.4, spacing 0.01, both z = 2.0.
  for (int i = 0; i < 16; ++i) {
    points.push_back({0.01 * (i % 4), 0.01 * (i / 4), 2.0});
    xs.push_back(10 + (i % 4));
    ys.push_back(10 + (i / 4));
    seeds.push_back(i);
  }
  for (int i = 0; i < 16; ++i) {
    points.push_back({0.4 + 0.01 * (i % 4), 0.01 * (i / 4), 2.0});
    xs.push_back(40 + (i % 4));
    ys.push_back(10 + (i / 4));
  }
  const std::vector<double> sw(points.size(), 1.0);
  const auto r = compute_isolation_weights(points, xs, ys, 11, 11, 60, 20, 0.0,
                                           seeds, sw, 1, params);
  for (size_t i = 0; i < 16; ++i) EXPECT_DOUBLE_EQ(r.weights[i], 1.0);
  for (size_t i = 16; i < 32; ++i) EXPECT_DOUBLE_EQ(r.weights[i], 0.0);
}

TEST(Isolation, DbscanIgnoresIsolatedNoise) {
  IsolationParams params;
  params.enable = true;
  params.method = "dbscan";
  params.confidence = 0.01;
  params.min_points = 1;
  params.dbscan_min_samples = 4;
  std::vector<IsolationPoint> points;
  std::vector<int> xs, ys;
  for (int i = 0; i < 16; ++i) {
    points.push_back({0.01 * (i % 4), 0.01 * (i / 4), 2.0});
    xs.push_back(10 + (i % 4));
    ys.push_back(10 + (i / 4));
  }
  points.push_back({2.0, 2.0, 2.0}); // isolated noise, far from the blob
  xs.push_back(80);
  ys.push_back(80);
  const std::vector<size_t> seeds = {0, 1, 2};
  const std::vector<double> sw(points.size(), 1.0);
  const auto r = compute_isolation_weights(points, xs, ys, 11, 11, 100, 100,
                                           0.0, seeds, sw, 1, params);
  for (size_t i = 0; i < 16; ++i) EXPECT_DOUBLE_EQ(r.weights[i], 1.0);
  EXPECT_DOUBLE_EQ(r.weights[16], 0.0);
}

TEST(Isolation, VoxelGroupsDenseCloud) {
  IsolationParams params;
  params.enable = true;
  params.method = "voxel";
  params.confidence = 0.01;
  params.min_points = 1;
  params.voxel_size = 0.05;
  std::vector<IsolationPoint> points;
  std::vector<int> xs, ys;
  std::vector<size_t> seeds;
  for (int i = 0; i < 36; ++i) {
    points.push_back({0.01 * (i % 6), 0.01 * (i / 6), 2.0});
    xs.push_back(10 + (i % 6));
    ys.push_back(10 + (i / 6));
    seeds.push_back(i);
  }
  const std::vector<double> sw(points.size(), 1.0);
  const auto r = compute_isolation_weights(points, xs, ys, 12, 12, 20, 20, 0.0,
                                           seeds, sw, 1, params);
  for (const double w : r.weights) {
    EXPECT_DOUBLE_EQ(w, 1.0);
  }
}

TEST(Isolation, UnknownMethodFallsBackToSoft) {
  std::vector<IsolationPoint> points = {
      {0, 0, 2.0}, {0, 0, 2.0}, {0, 0, 2.0}, {0, 0, 2.7}};
  const std::vector<int> xs = {10, 11, 12, 13}, ys = {10, 10, 10, 10};
  const std::vector<size_t> seeds = {0, 1, 2};
  const std::vector<double> sw(4, 1.0);
  IsolationParams soft;
  soft.enable = true;
  soft.method = "soft";
  soft.confidence = 0.01;
  soft.min_points = 1;
  IsolationParams bogus = soft;
  bogus.method = "bogus";
  const auto a = compute_isolation_weights(points, xs, ys, 11, 10, 20, 20, 0.0,
                                           seeds, sw, 1, soft);
  const auto b = compute_isolation_weights(points, xs, ys, 11, 10, 20, 20, 0.0,
                                           seeds, sw, 1, bogus);
  ASSERT_EQ(a.weights.size(), b.weights.size());
  for (size_t i = 0; i < a.weights.size(); ++i) {
    EXPECT_DOUBLE_EQ(a.weights[i], b.weights[i]);
  }
}

} // namespace
} // namespace yolo_ros::depth
