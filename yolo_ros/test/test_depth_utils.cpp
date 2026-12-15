// Copyright (C) 2026 Alejandro González Cantón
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
#include <numeric>
#include <vector>

#include "geometry_msgs/msg/point32.hpp"
#include "yolo_ros/3d/depth_utils.hpp"

namespace yolo_ros::depth {
namespace {

sensor_msgs::msg::CameraInfo make_camera(int w, int h, double fx, double fy,
                                         double cx, double cy) {
  sensor_msgs::msg::CameraInfo info;
  info.width = static_cast<uint32_t>(w);
  info.height = static_cast<uint32_t>(h);
  info.k = {fx, 0.0, cx, 0.0, fy, cy, 0.0, 0.0, 1.0};
  return info;
}

TEST(Stats, Median) {
  EXPECT_DOUBLE_EQ(median({1.0, 3.0, 2.0}), 2.0);
  EXPECT_DOUBLE_EQ(median({4.0, 1.0, 3.0, 2.0}), 2.5);
  EXPECT_DOUBLE_EQ(median({}), 0.0);
}

TEST(Stats, PercentileSortedLinear) {
  const std::vector<double> v = {1.0, 2.0, 3.0, 4.0};
  EXPECT_DOUBLE_EQ(percentile_sorted(v, 0.0), 1.0);
  EXPECT_DOUBLE_EQ(percentile_sorted(v, 0.5), 2.5);
  EXPECT_DOUBLE_EQ(percentile_sorted(v, 0.25), 1.75);
  EXPECT_DOUBLE_EQ(percentile_sorted(v, 1.0), 4.0);
}

TEST(Stats, WeightedMean) {
  EXPECT_NEAR(weighted_mean({1.0, 2.0}, {1.0, 3.0}), 1.75, 1e-9);
  // Zero total weight falls back to the median.
  EXPECT_DOUBLE_EQ(weighted_mean({5.0, 1.0, 3.0}, {0.0, 0.0, 0.0}), 3.0);
}

TEST(Stats, SpatialWeightsCenterIsMaxAndFloorHolds) {
  const auto center = compute_spatial_weights({50}, {50}, 50, 50, 20, 20);
  ASSERT_EQ(center.size(), 1u);
  EXPECT_NEAR(center[0], 1.0, 1e-9);

  const auto corner = compute_spatial_weights({0}, {0}, 500, 500, 20, 20);
  ASSERT_EQ(corner.size(), 1u);
  EXPECT_NEAR(corner[0], 0.3, 1e-9);

  const auto sym = compute_spatial_weights({40, 60}, {50, 50}, 50, 50, 20, 20);
  ASSERT_EQ(sym.size(), 2u);
  EXPECT_NEAR(sym[0], sym[1], 1e-12);
}

TEST(Stats, SpatialWeightsFollowRotatedBox) {
  // With theta = pi/2 the box's width axis runs along y. A point half a width
  // above the centre sits on the local x axis (normalized distance 1), so its
  // weight is the Gaussian value, not the 0.3 floor it would get from the
  // axis-aligned envelope (normalized distance 4).
  constexpr double pi = 3.14159265358979323846;
  const auto w = compute_spatial_weights({50}, {90}, 50, 50, 80, 20, pi / 2.0);
  ASSERT_EQ(w.size(), 1u);
  EXPECT_NEAR(w[0], std::exp(-0.5 * std::pow(1.0 / 0.8, 2.0)), 1e-6);
}

TEST(Stats, DepthBoundsOrdering) {
  const std::vector<double> depth = {1.00, 1.01, 1.02, 1.03, 1.04,
                                     1.05, 1.06, 1.07, 1.08, 1.09};
  const std::vector<double> weight(depth.size(), 1.0);
  const auto b = compute_depth_bounds_weighted(depth, weight);
  EXPECT_LE(b.min, b.center);
  EXPECT_LE(b.center, b.max);
  EXPECT_NEAR(b.center, 1.04, 1e-6);
}

TEST(Stats, DepthBoundsDegenerateConstant) {
  const std::vector<double> depth = {2.0, 2.0, 2.0, 2.0};
  const std::vector<double> weight(depth.size(), 1.0);
  const auto b = compute_depth_bounds_weighted(depth, weight);
  EXPECT_DOUBLE_EQ(b.center, 2.0);
  EXPECT_DOUBLE_EQ(b.min, 2.0);
  EXPECT_DOUBLE_EQ(b.max, 2.0);
}

TEST(Stats, DepthBoundsSmallSample) {
  const std::vector<double> depth = {1.0, 2.0, 3.0};
  const std::vector<double> weight(depth.size(), 1.0);
  const auto b = compute_depth_bounds_weighted(depth, weight);
  EXPECT_DOUBLE_EQ(b.center, 2.0);
  EXPECT_DOUBLE_EQ(b.min, 1.0);
  EXPECT_DOUBLE_EQ(b.max, 3.0);
}

TEST(Stats, DepthBoundsKeepsConnectedTail) {
  // A compact object with a gradual, continuous tail. The MAD/IQR filter
  // would truncate the tail; the connected-range extension must keep it.
  std::vector<double> depth(381, 2.0);
  std::vector<double> weight(381, 1.0);

  for (int i = 0; i < 19; ++i) {
    depth.push_back(2.0 + 0.021 * i);
    weight.push_back(1.0);
  }

  const auto b = compute_depth_bounds_weighted(depth, weight);
  EXPECT_GT(b.max - b.min, 0.25);
}

TEST(Stats, DepthBoundsExcludesSeparatedBackground) {
  // A separated background plane must not be pulled into the object range.
  std::vector<double> depth(300, 2.0);
  depth.insert(depth.end(), 100, 3.0);
  const std::vector<double> weight(depth.size(), 1.0);

  const auto b = compute_depth_bounds_weighted(depth, weight);
  EXPECT_LT(b.max - b.min, 0.15);
}

TEST(Stats, AxisBoundsRejectsOutlier) {
  const std::vector<double> val = {0.0, 0.0, 0.0, 0.0, 100.0};
  const std::vector<double> w(val.size(), 1.0);
  const auto b = compute_axis_bounds(val, w, 4.5, 0.06, 0.50);
  EXPECT_NEAR(b.center, 0.0, 1e-9);
  EXPECT_LT(b.max, 1.0);
  EXPECT_GT(b.max, b.min);
}

TEST(Stats, AxisBoundsSmallSample) {
  const std::vector<double> val = {3.0, 1.0, 2.0};
  const std::vector<double> w(val.size(), 1.0);
  const auto b = compute_axis_bounds(val, w, 4.5, 0.06, 0.50);
  EXPECT_DOUBLE_EQ(b.center, 2.0);
  EXPECT_DOUBLE_EQ(b.min, 1.0);
  EXPECT_DOUBLE_EQ(b.max, 3.0);
}

TEST(Stats, AxisBoundsEmptyIsSafe) {
  const auto b = compute_axis_bounds({}, {}, 4.5, 0.06, 0.50);
  EXPECT_DOUBLE_EQ(b.center, 0.0);
  EXPECT_DOUBLE_EQ(b.min, 0.0);
  EXPECT_DOUBLE_EQ(b.max, 0.0);
}

TEST(Stats, AxisBoundsZeroWeightsIsSafe) {
  const std::vector<double> val = {1.0, 2.0, 3.0, 4.0};
  const std::vector<double> w(val.size(), 0.0);
  const auto b = compute_axis_bounds(val, w, 4.5, 0.06, 0.50);
  EXPECT_NEAR(b.center, 2.5, 1e-9);
  EXPECT_NEAR(b.min, 1.0, 1e-9);
  EXPECT_NEAR(b.max, 4.0, 1e-9);
}

TEST(Pixel, DepthAtPixel16UC1And32FC1) {
  cv::Mat mm16(4, 4, CV_16UC1, cv::Scalar(1000));
  EXPECT_DOUBLE_EQ(depth_at_pixel(mm16, 0, 0, 1000), 1.0);

  cv::Mat m32(4, 4, CV_32FC1, cv::Scalar(1.5f));
  EXPECT_DOUBLE_EQ(depth_at_pixel(m32, 3, 3, 1000), 1.5);
}

TEST(Pixel, DepthAtPixelOutOfRangeIsZero) {
  cv::Mat depth(4, 4, CV_16UC1, cv::Scalar(1000));
  EXPECT_DOUBLE_EQ(depth_at_pixel(depth, -1, 0, 1000), 0.0);
  EXPECT_DOUBLE_EQ(depth_at_pixel(depth, 0, -1, 1000), 0.0);
  EXPECT_DOUBLE_EQ(depth_at_pixel(depth, 4, 0, 1000), 0.0);
  EXPECT_DOUBLE_EQ(depth_at_pixel(depth, 0, 4, 1000), 0.0);
  EXPECT_DOUBLE_EQ(depth_at_pixel(cv::Mat(), 0, 0, 1000), 0.0);
}

TEST(Pixel, DepthAtPixelZeroDivisorIsZero) {
  cv::Mat depth(4, 4, CV_16UC1, cv::Scalar(1000));
  EXPECT_DOUBLE_EQ(depth_at_pixel(depth, 0, 0, 0), 0.0);
}

TEST(Pixel, DepthAtPixelUnsupportedTypeIsZero) {
  cv::Mat depth(4, 4, CV_8UC1, cv::Scalar(10));
  EXPECT_DOUBLE_EQ(depth_at_pixel(depth, 0, 0, 1000), 0.0);
}

TEST(Quaternion, Rotates90AboutZ) {
  constexpr double k = 0.7071067811865476;
  const std::array<double, 4> q = {k, 0.0, 0.0, k};
  const auto v = qv_mult(q, {1.0, 0.0, 0.0});
  EXPECT_NEAR(v[0], 0.0, 1e-9);
  EXPECT_NEAR(v[1], 1.0, 1e-9);
  EXPECT_NEAR(v[2], 0.0, 1e-9);
}

TEST(Lifting, KeypointsBackProject) {
  cv::Mat depth(100, 100, CV_32FC1, cv::Scalar(2.0f));
  const auto info = make_camera(100, 100, 100.0, 100.0, 0.0, 0.0);
  yolo_msgs::msg::Detection det;
  yolo_msgs::msg::KeyPoint2D kp;
  kp.id = 1;
  kp.point.x = 50.0;
  kp.point.y = 50.0;
  kp.score = 0.9f;
  det.keypoints.data.push_back(kp);

  const auto kp3d = convert_keypoints_to_3d(depth, info, det, 1000);
  ASSERT_EQ(kp3d.data.size(), 1u);
  EXPECT_NEAR(kp3d.data[0].point.x, 1.0, 1e-6);
  EXPECT_NEAR(kp3d.data[0].point.y, 1.0, 1e-6);
  EXPECT_NEAR(kp3d.data[0].point.z, 2.0, 1e-6);
  EXPECT_EQ(kp3d.data[0].id, 1);
  EXPECT_FLOAT_EQ(kp3d.data[0].score, 0.9f);
}

TEST(Lifting, KeypointsBackProjectAsymmetric) {
  cv::Mat depth(480, 640, CV_32FC1, cv::Scalar(2.0f));
  const auto info = make_camera(640, 480, 600.0, 500.0, 320.0, 240.0);
  yolo_msgs::msg::Detection det;
  yolo_msgs::msg::KeyPoint2D kp;
  kp.id = 1;
  kp.point.x = 400.0;
  kp.point.y = 100.0;
  kp.score = 0.9f;
  det.keypoints.data.push_back(kp);

  const auto kp3d = convert_keypoints_to_3d(depth, info, det, 1000);
  ASSERT_EQ(kp3d.data.size(), 1u);
  // x is derived from the column (point.x), y from the row (point.y).
  EXPECT_NEAR(kp3d.data[0].point.x, 2.0 * (400.0 - 320.0) / 600.0, 1e-6);
  EXPECT_NEAR(kp3d.data[0].point.y, 2.0 * (100.0 - 240.0) / 500.0, 1e-6);
  EXPECT_NEAR(kp3d.data[0].point.z, 2.0, 1e-6);
}

TEST(Lifting, KeypointsSkipInvalidDepth) {
  cv::Mat depth(100, 100, CV_32FC1, cv::Scalar(0.0f));
  const auto info = make_camera(100, 100, 100.0, 100.0, 50.0, 50.0);
  yolo_msgs::msg::Detection det;
  yolo_msgs::msg::KeyPoint2D kp;
  kp.id = 1;
  kp.point.x = 50.0;
  kp.point.y = 50.0;
  det.keypoints.data.push_back(kp);
  EXPECT_TRUE(convert_keypoints_to_3d(depth, info, det, 1000).data.empty());
}

TEST(Lifting, KeypointsUseImageDimensionsWhenCameraInfoSizeIsZero) {
  cv::Mat depth(100, 100, CV_32FC1, cv::Scalar(2.0f));
  // Some CameraInfo publishers leave width/height at zero. Clamping must use
  // the depth image dimensions, not (0 - 1), which is undefined for
  // std::clamp().
  const auto info = make_camera(0, 0, 100.0, 100.0, 50.0, 50.0);
  yolo_msgs::msg::Detection det;
  yolo_msgs::msg::KeyPoint2D kp;
  kp.id = 1;
  kp.point.x = 50.0;
  kp.point.y = 50.0;
  kp.score = 0.9f;
  det.keypoints.data.push_back(kp);

  const auto kp3d = convert_keypoints_to_3d(depth, info, det, 1000);
  ASSERT_EQ(kp3d.data.size(), 1u);
  EXPECT_NEAR(kp3d.data[0].point.z, 2.0, 1e-6);
}

TEST(Lifting, KeypointsRejectZeroFocalLength) {
  cv::Mat depth(100, 100, CV_32FC1, cv::Scalar(2.0f));
  const auto info = make_camera(100, 100, 0.0, 100.0, 50.0, 50.0);
  yolo_msgs::msg::Detection det;
  yolo_msgs::msg::KeyPoint2D kp;
  kp.id = 1;
  kp.point.x = 60.0;
  kp.point.y = 50.0;
  det.keypoints.data.push_back(kp);

  // A zero focal length would divide by zero and publish inf/NaN coordinates.
  EXPECT_TRUE(convert_keypoints_to_3d(depth, info, det, 1000).data.empty());
}

TEST(Lifting, KeypointsUseNeighborhoodMedian) {
  cv::Mat depth(5, 5, CV_32FC1, cv::Scalar(2.0f));
  // A single-pixel outlier at the keypoint must not leak into the 3D point.
  depth.at<float>(2, 2) = 10.0f;
  const auto info = make_camera(5, 5, 100.0, 100.0, 2.0, 2.0);
  yolo_msgs::msg::Detection det;
  yolo_msgs::msg::KeyPoint2D kp;
  kp.id = 1;
  kp.point.x = 2.0;
  kp.point.y = 2.0;
  det.keypoints.data.push_back(kp);

  const auto kp3d = convert_keypoints_to_3d(depth, info, det, 1000);
  ASSERT_EQ(kp3d.data.size(), 1u);
  EXPECT_NEAR(kp3d.data[0].point.z, 2.0, 1e-6);
}

TEST(Lifting, BoxConstantDepth) {
  cv::Mat depth(100, 100, CV_32FC1, cv::Scalar(2.0f));
  const auto info = make_camera(100, 100, 100.0, 100.0, 50.0, 50.0);
  yolo_msgs::msg::Detection det;
  det.bbox.center.position.x = 50.0;
  det.bbox.center.position.y = 50.0;
  det.bbox.size.x = 20.0;
  det.bbox.size.y = 20.0;

  const auto box = convert_bb_to_3d(depth, info, det, 1000);
  ASSERT_TRUE(box.has_value());
  EXPECT_NEAR(box->center.position.z, 2.0, 1e-6);
  EXPECT_NEAR(box->center.position.x, 0.0, 0.01);
  EXPECT_NEAR(box->center.position.y, 0.0, 0.01);
}

TEST(Lifting, BoxHasIdentityOrientationWhenDisabled) {
  cv::Mat depth(100, 100, CV_32FC1, cv::Scalar(2.0f));
  const auto info = make_camera(100, 100, 100.0, 100.0, 50.0, 50.0);
  yolo_msgs::msg::Detection det;
  det.bbox.center.position.x = 50.0;
  det.bbox.center.position.y = 50.0;
  det.bbox.size.x = 20.0;
  det.bbox.size.y = 20.0;

  // Orientation estimation is disabled by default, so the box must keep the
  // identity quaternion that geometry_msgs/Pose initializes (w = 1).
  const auto box = convert_bb_to_3d(depth, info, det, 1000);
  ASSERT_TRUE(box.has_value());
  EXPECT_DOUBLE_EQ(box->center.orientation.x, 0.0);
  EXPECT_DOUBLE_EQ(box->center.orientation.y, 0.0);
  EXPECT_DOUBLE_EQ(box->center.orientation.z, 0.0);
  EXPECT_DOUBLE_EQ(box->center.orientation.w, 1.0);
}

TEST(Lifting, BoxConstantDepthAsymmetric) {
  cv::Mat depth(480, 640, CV_32FC1, cv::Scalar(2.0f));
  const auto info = make_camera(640, 480, 600.0, 500.0, 320.0, 240.0);
  yolo_msgs::msg::Detection det;
  det.bbox.center.position.x = 340.0;
  det.bbox.center.position.y = 220.0;
  det.bbox.size.x = 20.0;
  det.bbox.size.y = 20.0;

  const auto box = convert_bb_to_3d(depth, info, det, 1000);
  ASSERT_TRUE(box.has_value());
  EXPECT_NEAR(box->center.position.z, 2.0, 1e-6);
  EXPECT_NEAR(box->center.position.x, 2.0 * (340.0 - 320.0) / 600.0, 0.015);
  EXPECT_NEAR(box->center.position.y, 2.0 * (220.0 - 240.0) / 500.0, 0.015);
}

TEST(Lifting, BoxNoValidDepthIsNullopt) {
  cv::Mat depth(100, 100, CV_32FC1, cv::Scalar(0.0f));
  const auto info = make_camera(100, 100, 100.0, 100.0, 50.0, 50.0);
  yolo_msgs::msg::Detection det;
  det.bbox.center.position.x = 50.0;
  det.bbox.center.position.y = 50.0;
  det.bbox.size.x = 20.0;
  det.bbox.size.y = 20.0;
  EXPECT_FALSE(convert_bb_to_3d(depth, info, det, 1000).has_value());
}

TEST(Lifting, BoxUsesRotatedObbRegion) {
  // Foreground is a vertical strip at columns 40..60; everything else is
  // background at 3 m. A 80x20 OBB rotated by 90 degrees lies exactly over the
  // strip, while its axis-aligned rectangle would mostly cover background.
  cv::Mat depth(100, 100, CV_32FC1, cv::Scalar(3.0f));
  depth.colRange(40, 61).setTo(1.0f);

  const auto info = make_camera(100, 100, 100.0, 100.0, 50.0, 50.0);
  yolo_msgs::msg::Detection det;
  det.bbox.center.position.x = 50.0;
  det.bbox.center.position.y = 50.0;
  det.bbox.size.x = 80.0;
  det.bbox.size.y = 20.0;
  constexpr double pi = 3.14159265358979323846;
  det.bbox.center.theta = pi / 2.0;

  const auto box = convert_bb_to_3d(depth, info, det, 1000);
  ASSERT_TRUE(box.has_value());
  EXPECT_NEAR(box->center.position.z, 1.0, 0.05);
}

TEST(Lifting, BoxKeepsConnectedDepthTail) {
  // A 20x20 object at 2 m with a connected, gradually receding tail up to
  // 2.4 m. The old mode/MAD filter truncated the tail; the connected-range
  // extension must keep the full Z extent in the baseline path.
  cv::Mat depth(100, 100, CV_32FC1, cv::Scalar(2.0f));

  for (int y = 0; y < 20; ++y) {
    depth.at<float>(40 + y, 59) = 2.0f + 0.021f * static_cast<float>(y);
  }

  const auto info = make_camera(100, 100, 100.0, 100.0, 50.0, 50.0);
  yolo_msgs::msg::Detection det;
  det.bbox.center.position.x = 50.0;
  det.bbox.center.position.y = 50.0;
  det.bbox.size.x = 20.0;
  det.bbox.size.y = 20.0;

  const auto box = convert_bb_to_3d(depth, info, det, 1000);
  ASSERT_TRUE(box.has_value());
  EXPECT_GT(box->size.z, 0.25);
  EXPECT_NEAR(box->center.position.z, 2.0, 0.15);
}

TEST(Lifting, BoxRejectsCameraInfoImageSizeMismatch) {
  cv::Mat depth(100, 100, CV_32FC1, cv::Scalar(2.0f));
  // The intrinsics describe a 50x50 image, but the depth image is 100x100.
  // Back-projecting with those intrinsics would place the box at the wrong
  // location, so the conversion must refuse the mismatch.
  const auto info = make_camera(50, 50, 100.0, 100.0, 25.0, 25.0);
  yolo_msgs::msg::Detection det;
  det.bbox.center.position.x = 50.0;
  det.bbox.center.position.y = 50.0;
  det.bbox.size.x = 20.0;
  det.bbox.size.y = 20.0;
  EXPECT_FALSE(convert_bb_to_3d(depth, info, det, 1000).has_value());
}

TEST(Lifting, OrientedBoxCenterFollowsObjectAxes) {
  // A triangular mask has an asymmetric point distribution along the object's
  // own axes, so the OBB center must be shifted from the camera-aligned robust
  // center by the midpoint of the projected extents.
  cv::Mat depth(200, 200, CV_32FC1, cv::Scalar(2.0f));
  const auto info = make_camera(200, 200, 200.0, 200.0, 100.0, 100.0);
  yolo_msgs::msg::Detection det;
  det.id = "1";
  det.bbox.center.position.x = 100.0;
  det.bbox.center.position.y = 100.0;
  det.bbox.size.x = 120.0;
  det.bbox.size.y = 120.0;
  const std::array<std::array<double, 2>, 3> corners = {
      {{40.0, 40.0}, {160.0, 40.0}, {40.0, 160.0}}};
  for (const auto &corner : corners) {
    yolo_msgs::msg::Point2D point;
    point.x = corner[0];
    point.y = corner[1];
    det.mask.data.push_back(point);
  }

  OrientationParams orient;
  orient.enable = true;
  orient.min_seg_points_for_orientation = 20;
  OrientationState state;

  const auto aligned = convert_bb_to_3d(depth, info, det, 1000);
  const auto oriented =
      convert_bb_to_3d(depth, info, det, 1000, orient, &state);
  ASSERT_TRUE(aligned.has_value());
  ASSERT_TRUE(oriented.has_value());
  ASSERT_FALSE(oriented->center.orientation.w == 1.0 &&
               oriented->center.orientation.x == 0.0 &&
               oriented->center.orientation.y == 0.0 &&
               oriented->center.orientation.z == 0.0);

  const double dx = oriented->center.position.x - aligned->center.position.x;
  const double dy = oriented->center.position.y - aligned->center.position.y;
  EXPECT_GT(std::sqrt(dx * dx + dy * dy), 0.01);
}

TEST(Transform, BoxIdentityAndTranslation) {
  yolo_msgs::msg::BoundingBox3D box;
  box.center.position.x = 1.0;
  box.center.position.y = 2.0;
  box.center.position.z = 3.0;
  box.center.orientation.w = 1.0;
  box.size.x = 4.0;
  box.size.y = 5.0;
  box.size.z = 6.0;

  const auto identity =
      transform_3d_box(box, {0.0, 0.0, 0.0}, {1.0, 0.0, 0.0, 0.0});
  EXPECT_DOUBLE_EQ(identity.center.position.x, 1.0);
  EXPECT_DOUBLE_EQ(identity.center.position.y, 2.0);
  EXPECT_DOUBLE_EQ(identity.center.position.z, 3.0);
  EXPECT_DOUBLE_EQ(identity.size.x, 4.0);

  const auto moved =
      transform_3d_box(box, {10.0, 20.0, 30.0}, {1.0, 0.0, 0.0, 0.0});
  EXPECT_DOUBLE_EQ(moved.center.position.x, 11.0);
  EXPECT_DOUBLE_EQ(moved.center.position.y, 22.0);
  EXPECT_DOUBLE_EQ(moved.center.position.z, 33.0);
}

TEST(Transform, AxisAlignedBoxComposesFrameRotation) {
  yolo_msgs::msg::BoundingBox3D box;
  box.center.orientation.w = 1.0;
  box.size.x = 4.0;
  box.size.y = 2.0;
  box.size.z = 6.0;
  constexpr double k = 0.7071067811865476;
  const std::array<double, 4> qz90 = {k, 0.0, 0.0, k};

  // A rigid transform must preserve the physical box: the local size stays
  // unchanged and the frame rotation is composed into the orientation. The
  // old behaviour rotated the size vector component-wise, which is only
  // correct for 90-degree axis permutations.
  const auto out = transform_3d_box(box, {0.0, 0.0, 0.0}, qz90);
  EXPECT_NEAR(out.size.x, 4.0, 1e-9);
  EXPECT_NEAR(out.size.y, 2.0, 1e-9);
  EXPECT_NEAR(out.size.z, 6.0, 1e-9);
  EXPECT_NEAR(out.center.orientation.x, 0.0, 1e-9);
  EXPECT_NEAR(out.center.orientation.y, 0.0, 1e-9);
  EXPECT_NEAR(out.center.orientation.z, k, 1e-9);
  EXPECT_NEAR(out.center.orientation.w, k, 1e-9);
}

TEST(Transform, AxisAlignedBoxHandlesArbitraryRotation) {
  yolo_msgs::msg::BoundingBox3D box;
  box.center.orientation.w = 1.0;
  box.size.x = 4.0;
  box.size.y = 2.0;
  box.size.z = 6.0;
  constexpr double pi = 3.14159265358979323846;
  const double c = std::cos(pi / 8.0);
  const double s = std::sin(pi / 8.0);
  const std::array<double, 4> qz45 = {c, 0.0, 0.0, s};

  const auto out = transform_3d_box(box, {0.0, 0.0, 0.0}, qz45);
  EXPECT_NEAR(out.size.x, 4.0, 1e-9);
  EXPECT_NEAR(out.size.y, 2.0, 1e-9);
  EXPECT_NEAR(out.size.z, 6.0, 1e-9);
  EXPECT_NEAR(out.center.orientation.z, s, 1e-9);
  EXPECT_NEAR(out.center.orientation.w, c, 1e-9);
}

TEST(Transform, OrientedBoxKeepsLocalSizeAndComposesOrientation) {
  yolo_msgs::msg::BoundingBox3D box;
  constexpr double k = 0.7071067811865476;
  box.center.orientation.w = k;
  box.center.orientation.z = k;
  box.size.x = 4.0;
  box.size.y = 2.0;
  box.size.z = 6.0;
  const std::array<double, 4> qz90 = {k, 0.0, 0.0, k};

  const auto out = transform_3d_box(box, {0.0, 0.0, 0.0}, qz90);
  EXPECT_DOUBLE_EQ(out.size.x, 4.0);
  EXPECT_DOUBLE_EQ(out.size.y, 2.0);
  EXPECT_DOUBLE_EQ(out.size.z, 6.0);
  // 90 deg frame rotation composed with a 90 deg box orientation = 180 deg z.
  EXPECT_NEAR(out.center.orientation.w, 0.0, 1e-9);
  EXPECT_NEAR(out.center.orientation.z, 1.0, 1e-9);
}

TEST(Transform, KeypointsTranslation) {
  yolo_msgs::msg::KeyPoint3DArray kps;
  yolo_msgs::msg::KeyPoint3D kp;
  kp.point.x = 1.0;
  kp.point.y = 2.0;
  kp.point.z = 3.0;
  kps.data.push_back(kp);

  const auto out =
      transform_3d_keypoints(kps, {10.0, 20.0, 30.0}, {1.0, 0.0, 0.0, 0.0});
  ASSERT_EQ(out.data.size(), 1u);
  EXPECT_DOUBLE_EQ(out.data[0].point.x, 11.0);
  EXPECT_DOUBLE_EQ(out.data[0].point.y, 22.0);
  EXPECT_DOUBLE_EQ(out.data[0].point.z, 33.0);
}

TEST(Transform, KeypointsRotation) {
  yolo_msgs::msg::KeyPoint3DArray kps;
  yolo_msgs::msg::KeyPoint3D kp;
  kp.point.x = 1.0;
  kp.point.y = 0.0;
  kp.point.z = 0.0;
  kps.data.push_back(kp);
  constexpr double k = 0.7071067811865476;

  const auto out =
      transform_3d_keypoints(kps, {0.0, 0.0, 0.0}, {k, 0.0, 0.0, k});
  ASSERT_EQ(out.data.size(), 1u);
  EXPECT_NEAR(out.data[0].point.x, 0.0, 1e-9);
  EXPECT_NEAR(out.data[0].point.y, 1.0, 1e-9);
  EXPECT_NEAR(out.data[0].point.z, 0.0, 1e-9);
}

TEST(Lifting, IsolationDisabledMatchesBaseline) {
  cv::Mat depth(100, 100, CV_32FC1, cv::Scalar(2.0f));
  const auto info = make_camera(100, 100, 100.0, 100.0, 50.0, 50.0);
  yolo_msgs::msg::Detection det;
  det.bbox.center.position.x = 50.0;
  det.bbox.center.position.y = 50.0;
  det.bbox.size.x = 20.0;
  det.bbox.size.y = 20.0;
  const auto base = convert_bb_to_3d(depth, info, det, 1000);
  const auto iso = convert_bb_to_3d(depth, info, det, 1000, OrientationParams(),
                                    nullptr, IsolationParams());
  ASSERT_TRUE(base.has_value());
  ASSERT_TRUE(iso.has_value());
  EXPECT_DOUBLE_EQ(base->center.position.x, iso->center.position.x);
  EXPECT_DOUBLE_EQ(base->center.position.z, iso->center.position.z);
  EXPECT_DOUBLE_EQ(base->size.z, iso->size.z);
}

TEST(Lifting, IsolationReducesBackgroundBias) {
  // 20x20 object at 2 m inside a 40x40 box; the rest of the box is at 3 m, so
  // the baseline depth mode locks onto the background.
  cv::Mat depth(100, 100, CV_32FC1, cv::Scalar(3.0f));
  depth.rowRange(40, 60).colRange(40, 60).setTo(2.0f);
  const auto info = make_camera(100, 100, 100.0, 100.0, 50.0, 50.0);
  yolo_msgs::msg::Detection det;
  det.bbox.center.position.x = 50.0;
  det.bbox.center.position.y = 50.0;
  det.bbox.size.x = 40.0;
  det.bbox.size.y = 40.0;
  IsolationParams iso;
  iso.enable = true;
  iso.method = "soft";
  const auto base = convert_bb_to_3d(depth, info, det, 1000);
  const auto improved = convert_bb_to_3d(depth, info, det, 1000,
                                         OrientationParams(), nullptr, iso);
  ASSERT_TRUE(base.has_value());
  ASSERT_TRUE(improved.has_value());
  EXPECT_NEAR(base->center.position.z, 3.0, 0.2);
  EXPECT_NEAR(improved->center.position.z, 2.0, 0.2);
  EXPECT_LT(std::abs(improved->center.position.z - 2.0),
            std::abs(base->center.position.z - 2.0));
}

TEST(Lifting, IsolationBoxOnlyTinyObjectStaysNearBaseline) {
  // A 5x5 object in a 40x40 box does not dominate the central seed window, so
  // the seed depth is the 3 m background; box-only isolation keeps the
  // background and the box stays at baseline. This is a known limitation: use
  // a mask or a larger detection for tiny objects.
  cv::Mat depth(100, 100, CV_32FC1, cv::Scalar(3.0f));
  depth.rowRange(48, 53).colRange(48, 53).setTo(2.0f);
  const auto info = make_camera(100, 100, 100.0, 100.0, 50.0, 50.0);
  yolo_msgs::msg::Detection det;
  det.bbox.center.position.x = 50.0;
  det.bbox.center.position.y = 50.0;
  det.bbox.size.x = 40.0;
  det.bbox.size.y = 40.0;
  IsolationParams iso;
  iso.enable = true;
  const auto base = convert_bb_to_3d(depth, info, det, 1000);
  const auto blended = convert_bb_to_3d(depth, info, det, 1000,
                                        OrientationParams(), nullptr, iso);
  ASSERT_TRUE(base.has_value());
  ASSERT_TRUE(blended.has_value());
  EXPECT_NEAR(blended->center.position.z, base->center.position.z, 0.2);
}

TEST(Lifting, IsolationMaskRemovesLooseBackground) {
  // The mask covers the whole 40x40 box (object + background); the depth band
  // must still reject the 3 m background.
  cv::Mat depth(100, 100, CV_32FC1, cv::Scalar(3.0f));
  depth.rowRange(40, 60).colRange(40, 60).setTo(2.0f);
  const auto info = make_camera(100, 100, 100.0, 100.0, 50.0, 50.0);
  yolo_msgs::msg::Detection det;
  det.bbox.center.position.x = 50.0;
  det.bbox.center.position.y = 50.0;
  det.bbox.size.x = 40.0;
  det.bbox.size.y = 40.0;
  // Mask.data is yolo_msgs/Point2D[] (float64 x, y), not geometry_msgs/Point32.
  const std::array<std::array<double, 2>, 4> corners = {
      {{30.0, 30.0}, {70.0, 30.0}, {70.0, 70.0}, {30.0, 70.0}}};
  for (const auto &corner : corners) {
    yolo_msgs::msg::Point2D point;
    point.x = corner[0];
    point.y = corner[1];
    det.mask.data.push_back(point);
  }
  IsolationParams iso;
  iso.enable = true;
  const auto base = convert_bb_to_3d(depth, info, det, 1000);
  const auto improved = convert_bb_to_3d(depth, info, det, 1000,
                                         OrientationParams(), nullptr, iso);
  ASSERT_TRUE(base.has_value());
  ASSERT_TRUE(improved.has_value());
  EXPECT_NEAR(base->center.position.z, 3.0, 0.2);
  EXPECT_NEAR(improved->center.position.z, 2.0, 0.2);
}

TEST(Lifting, IsolationMaskSeedsOnOffCentreObject) {
  // A loose mask extends to the left of a 40x40 box centred at (50,50): the
  // 20x20 object sits at columns 20..39, so a seed window centred on the box
  // would land on the 3 m background. The mask-point weighted centroid must
  // move the seed window onto the object so isolation finds its 2 m cluster.
  cv::Mat depth(100, 100, CV_32FC1, cv::Scalar(3.0f));
  depth.rowRange(40, 60).colRange(20, 40).setTo(2.0f);
  const auto info = make_camera(100, 100, 100.0, 100.0, 50.0, 50.0);
  yolo_msgs::msg::Detection det;
  det.bbox.center.position.x = 50.0;
  det.bbox.center.position.y = 50.0;
  det.bbox.size.x = 40.0;
  det.bbox.size.y = 40.0;
  // Loose mask: rows 35..64, columns 15..44 (400 object + 500 background px).
  const std::array<std::array<double, 2>, 4> corners = {
      {{15.0, 35.0}, {44.0, 35.0}, {44.0, 64.0}, {15.0, 64.0}}};
  for (const auto &corner : corners) {
    yolo_msgs::msg::Point2D point;
    point.x = corner[0];
    point.y = corner[1];
    det.mask.data.push_back(point);
  }
  IsolationParams iso;
  iso.enable = true;
  iso.method = "soft";
  const auto base = convert_bb_to_3d(depth, info, det, 1000);
  const auto isolated = convert_bb_to_3d(depth, info, det, 1000,
                                         OrientationParams(), nullptr, iso);
  ASSERT_TRUE(base.has_value());
  ASSERT_TRUE(isolated.has_value());
  // Baseline samples the whole mask and locks onto the 3 m background.
  EXPECT_NEAR(base->center.position.z, 3.0, 0.2);
  // Mask-centroid seeding finds the object at 2 m.
  EXPECT_NEAR(isolated->center.position.z, 2.0, 0.2);
}

TEST(Lifting, IsolationStrideTwoLargeBox) {
  // 250x250 box >= 40000 px^2, so sampling uses stride 2; Euclidean isolation
  // must still keep the lattice connected.
  cv::Mat depth(300, 300, CV_32FC1, cv::Scalar(2.0f));
  const auto info = make_camera(300, 300, 100.0, 100.0, 150.0, 150.0);
  yolo_msgs::msg::Detection det;
  det.bbox.center.position.x = 150.0;
  det.bbox.center.position.y = 150.0;
  det.bbox.size.x = 250.0;
  det.bbox.size.y = 250.0;
  IsolationParams iso;
  iso.enable = true;
  iso.method = "euclidean";
  const auto box = convert_bb_to_3d(depth, info, det, 1000, OrientationParams(),
                                    nullptr, iso);
  ASSERT_TRUE(box.has_value());
  EXPECT_NEAR(box->center.position.z, 2.0, 0.05);
}

TEST(Lifting, IsolationKeepsBoxWhenObjectExceedsBand) {
  // A 20x20 object whose depth spans ~1.1 m, wider than the adaptive band.
  // Isolation may trim part of it, but the box must remain valid and keep a
  // substantial Z extent; raising cluster.depth_band is the documented remedy.
  cv::Mat depth(100, 100, CV_32FC1, cv::Scalar(2.0f));
  for (int y = 40; y < 60; ++y) {
    depth.row(y).colRange(40, 60).setTo(2.0f + 0.06f * (y - 40));
  }
  const auto info = make_camera(100, 100, 100.0, 100.0, 50.0, 50.0);
  yolo_msgs::msg::Detection det;
  det.bbox.center.position.x = 50.0;
  det.bbox.center.position.y = 50.0;
  det.bbox.size.x = 20.0;
  det.bbox.size.y = 20.0;
  IsolationParams iso;
  iso.enable = true;
  iso.method = "euclidean";
  const auto guarded = convert_bb_to_3d(depth, info, det, 1000,
                                        OrientationParams(), nullptr, iso);
  ASSERT_TRUE(guarded.has_value());
  EXPECT_GT(guarded->size.z, 0.5);
}

TEST(Lifting, IsolationNulloptOnEmptyRegion) {
  cv::Mat depth(100, 100, CV_32FC1, cv::Scalar(0.0f));
  const auto info = make_camera(100, 100, 100.0, 100.0, 50.0, 50.0);
  yolo_msgs::msg::Detection det;
  det.bbox.center.position.x = 50.0;
  det.bbox.center.position.y = 50.0;
  det.bbox.size.x = 20.0;
  det.bbox.size.y = 20.0;
  IsolationParams iso;
  iso.enable = true;
  EXPECT_FALSE(convert_bb_to_3d(depth, info, det, 1000, OrientationParams(),
                                nullptr, iso)
                   .has_value());
}

TEST(Lifting, IsolationJitterNotHigher) {
  const auto info = make_camera(100, 100, 100.0, 100.0, 50.0, 50.0);
  yolo_msgs::msg::Detection det;
  det.bbox.center.position.x = 50.0;
  det.bbox.center.position.y = 50.0;
  det.bbox.size.x = 20.0;
  det.bbox.size.y = 20.0;
  IsolationParams iso;
  iso.enable = true;
  std::vector<double> base_z, iso_z;
  for (int frame = 0; frame < 20; ++frame) {
    cv::Mat depth(100, 100, CV_32FC1);
    for (int y = 0; y < 100; ++y) {
      for (int x = 0; x < 100; ++x) {
        depth.at<float>(y, x) =
            2.0f + 0.01f * std::sin(0.7f * frame + 0.1f * (x + y));
      }
    }
    const auto b = convert_bb_to_3d(depth, info, det, 1000);
    const auto i = convert_bb_to_3d(depth, info, det, 1000, OrientationParams(),
                                    nullptr, iso);
    ASSERT_TRUE(b.has_value());
    ASSERT_TRUE(i.has_value());
    base_z.push_back(b->center.position.z);
    iso_z.push_back(i->center.position.z);
  }
  const auto stddev = [](const std::vector<double> &v) {
    const double m = std::accumulate(v.begin(), v.end(), 0.0) / v.size();
    double s = 0.0;
    for (const double x : v) s += (x - m) * (x - m);
    return std::sqrt(s / v.size());
  };
  EXPECT_LE(stddev(iso_z), 1.2 * stddev(base_z) + 1e-9);
}

TEST(Lifting, IsolationPreservesConnectedTail) {
  cv::Mat depth(100, 100, CV_32FC1, cv::Scalar(2.0f));
  for (int y = 0; y < 20; ++y) {
    depth.at<float>(40 + y, 59) = 2.0f + 0.021f * static_cast<float>(y);
  }
  const auto info = make_camera(100, 100, 100.0, 100.0, 50.0, 50.0);
  yolo_msgs::msg::Detection det;
  det.bbox.center.position.x = 50.0;
  det.bbox.center.position.y = 50.0;
  det.bbox.size.x = 20.0;
  det.bbox.size.y = 20.0;
  IsolationParams iso;
  iso.enable = true;
  const auto box = convert_bb_to_3d(depth, info, det, 1000, OrientationParams(),
                                    nullptr, iso);
  ASSERT_TRUE(box.has_value());
  EXPECT_GT(box->size.z, 0.25);
  EXPECT_NEAR(box->center.position.z, 2.0, 0.15);
}

} // namespace
} // namespace yolo_ros::depth
