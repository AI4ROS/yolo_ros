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
/// @brief Exponential moving average filter for 3D boxes, keyed by track id.

#ifndef YOLO_ROS__3D__TEMPORAL_FILTER_HPP_
#define YOLO_ROS__3D__TEMPORAL_FILTER_HPP_

#include <string>
#include <unordered_map>

#include "yolo_msgs/msg/bounding_box3_d.hpp"

namespace yolo_ros::depth {

/// @brief Temporal-filter options.
struct FilterParams {
  /// @brief Enable filtering.
  bool enable = true;
  /// @brief Weight of the new measurement in [0, 1].
  double alpha = 0.5;
  /// @brief Reject measurements farther than this from the estimate (m).
  double max_jump = 1.0;
  /// @brief Drop stale track state after this many seconds.
  double timeout = 2.0;
};

/// @brief Exponential moving average over 3D box centre, size and orientation,
/// keyed by track id.
class BoxTemporalFilter {
public:
  explicit BoxTemporalFilter(const FilterParams &params = FilterParams());

  /// @brief Replace the filter options (alpha/max_jump/timeout clamped).
  void set_params(const FilterParams &params);

  /// @brief Forget every track.
  void reset();

  /// @brief Filter one measurement.
  /// @param[in] id Track id; empty and "0" pass through unchanged.
  /// @param[in] measurement New box.
  /// @param[in] stamp_sec Measurement timestamp in seconds.
  /// @return The box to publish.
  yolo_msgs::msg::BoundingBox3D
  update(const std::string &id,
         const yolo_msgs::msg::BoundingBox3D &measurement, double stamp_sec);

private:
  struct State {
    yolo_msgs::msg::BoundingBox3D box;
    double last_stamp = 0.0;
  };

  FilterParams params_;
  std::unordered_map<std::string, State> states_;
};

} // namespace yolo_ros::depth

#endif // YOLO_ROS__3D__TEMPORAL_FILTER_HPP_
