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

#include <cmath>

#include "yolo_ros/3d/temporal_filter.hpp"

namespace yolo_ros::depth {
namespace {

yolo_msgs::msg::BoundingBox3D make_box(double x, double y, double z,
                                       double sx = 1.0, double sy = 1.0,
                                       double sz = 1.0) {
  yolo_msgs::msg::BoundingBox3D box;
  box.center.position.x = x;
  box.center.position.y = y;
  box.center.position.z = z;
  box.center.orientation.w = 1.0;
  box.size.x = sx;
  box.size.y = sy;
  box.size.z = sz;
  return box;
}

TEST(TemporalFilter, EmaSmoothsCenterAndSize) {
  FilterParams p;
  p.alpha = 0.5;
  p.max_jump = 10.0;
  p.timeout = 10.0;
  BoxTemporalFilter filter(p);

  const auto first = filter.update("1", make_box(0.0, 0.0, 1.0, 2.0), 0.0);
  EXPECT_DOUBLE_EQ(first.center.position.x, 0.0);

  const auto second = filter.update("1", make_box(2.0, 0.0, 1.0, 4.0), 1.0);
  EXPECT_DOUBLE_EQ(second.center.position.x, 1.0);
  EXPECT_DOUBLE_EQ(second.size.x, 3.0);
}

TEST(TemporalFilter, RejectsJumpLargerThanMaxJump) {
  FilterParams p;
  p.alpha = 0.5;
  p.max_jump = 0.5;
  p.timeout = 10.0;
  BoxTemporalFilter filter(p);

  filter.update("1", make_box(0.0, 0.0, 1.0), 0.0);
  const auto out = filter.update("1", make_box(5.0, 0.0, 1.0), 1.0);
  EXPECT_DOUBLE_EQ(out.center.position.x, 0.0);
}

TEST(TemporalFilter, PersistentJumpResetsAfterTimeout) {
  FilterParams p;
  p.max_jump = 0.5;
  p.timeout = 1.0;
  BoxTemporalFilter filter(p);

  filter.update("1", make_box(0.0, 0.0, 1.0), 0.0);
  const auto rejected = filter.update("1", make_box(5.0, 0.0, 1.0), 0.5);
  EXPECT_DOUBLE_EQ(rejected.center.position.x, 0.0);

  const auto reset = filter.update("1", make_box(5.0, 0.0, 1.0), 2.0);
  EXPECT_DOUBLE_EQ(reset.center.position.x, 5.0);
}

TEST(TemporalFilter, UntrackedAndEmptyIdsBypass) {
  FilterParams p;
  p.alpha = 0.1;
  BoxTemporalFilter filter(p);

  filter.update("0", make_box(0.0, 0.0, 1.0), 0.0);
  EXPECT_DOUBLE_EQ(
      filter.update("0", make_box(5.0, 0.0, 1.0), 1.0).center.position.x, 5.0);

  filter.update("", make_box(0.0, 0.0, 1.0), 0.0);
  EXPECT_DOUBLE_EQ(
      filter.update("", make_box(5.0, 0.0, 1.0), 1.0).center.position.x, 5.0);
}

TEST(TemporalFilter, DisabledBypasses) {
  FilterParams p;
  p.enable = false;
  BoxTemporalFilter filter(p);
  filter.update("1", make_box(0.0, 0.0, 1.0), 0.0);
  EXPECT_DOUBLE_EQ(
      filter.update("1", make_box(5.0, 0.0, 1.0), 1.0).center.position.x, 5.0);
}

TEST(TemporalFilter, OrientationSignAlignedBeforeSmoothing) {
  FilterParams p;
  p.alpha = 0.5;
  BoxTemporalFilter filter(p);

  auto a = make_box(0.0, 0.0, 1.0);
  auto b = make_box(0.0, 0.0, 1.0);
  b.center.orientation.w = -1.0; // same rotation as identity

  filter.update("1", a, 0.0);
  const auto out = filter.update("1", b, 1.0);
  EXPECT_NEAR(std::abs(out.center.orientation.w), 1.0, 1e-9);
}

TEST(TemporalFilter, AlphaIsClamped) {
  FilterParams p;
  p.alpha = 2.0;
  p.max_jump = 10.0;
  BoxTemporalFilter filter(p);
  filter.update("1", make_box(0.0, 0.0, 1.0), 0.0);
  // alpha clamped to 1 means the new measurement is taken verbatim.
  EXPECT_DOUBLE_EQ(
      filter.update("1", make_box(3.0, 0.0, 1.0), 1.0).center.position.x, 3.0);
}

} // namespace
} // namespace yolo_ros::depth
