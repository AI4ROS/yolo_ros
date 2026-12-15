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

/// @file
/// @brief Per-point isolation weights that separate an object from background.

#ifndef YOLO_ROS__3D__OBJECT_ISOLATION_HPP_
#define YOLO_ROS__3D__OBJECT_ISOLATION_HPP_

#include <array>
#include <cstddef>
#include <string>
#include <vector>

namespace yolo_ros::depth {

/// @brief A sampled 3D point in the camera frame (x, y, z), in metres.
using IsolationPoint = std::array<double, 3>;

/// @brief Isolation options.
struct IsolationParams {
  /// @brief Enable isolation.
  bool enable = false;
  /// @brief Isolation method ("soft", and later "euclidean"/"dbscan"/"voxel").
  std::string method = "soft";
  /// @brief Minimum neighbour tolerance (m).
  double tolerance = 0.05;
  /// @brief Minimum depth band around the object depth (m).
  double depth_band = 0.40;
  /// @brief Minimum number of sampled points required to isolate.
  int min_points = 20;
  /// @brief Confidence fraction below which the gate blends to baseline.
  double confidence = 0.25;
  /// @brief DBSCAN minimum samples per cluster.
  int dbscan_min_samples = 8;
  /// @brief Voxel size for the voxel method (m).
  double voxel_size = 0.05;
};

/// @brief Per-point isolation weights and the resulting gate state.
struct IsolationResult {
  /// @brief Weight in [0, 1] for every input point.
  std::vector<double> weights;
  /// @brief Whether isolation was applied at full strength.
  bool used_isolation = false;
  /// @brief Retained weighted fraction of points.
  double confidence = 0.0;
};

/// @brief Compute per-point isolation weights for one detection.
/// @param[in] points Sampled 3D points in the camera frame.
/// @param[in] xs Pixel x coordinate of every point.
/// @param[in] ys Pixel y coordinate of every point.
/// @param[in] box_center_x Box centre x in pixels.
/// @param[in] box_center_y Box centre y in pixels.
/// @param[in] box_size_x Box width in pixels.
/// @param[in] box_size_y Box height in pixels.
/// @param[in] theta Box orientation in radians.
/// @param[in] seed_indices Indices of points considered part of the object.
/// @param[in] spatial_weights Per-point spatial weights.
/// @param[in] stride Sampling stride used to collect the points.
/// @param[in] params Isolation options.
/// @return Per-point weights and the gate state.
IsolationResult compute_isolation_weights(
    const std::vector<IsolationPoint> &points, const std::vector<int> &xs,
    const std::vector<int> &ys, int box_center_x, int box_center_y,
    int box_size_x, int box_size_y, double theta,
    const std::vector<std::size_t> &seed_indices,
    const std::vector<double> &spatial_weights, int stride,
    const IsolationParams &params);

} // namespace yolo_ros::depth

#endif // YOLO_ROS__3D__OBJECT_ISOLATION_HPP_
