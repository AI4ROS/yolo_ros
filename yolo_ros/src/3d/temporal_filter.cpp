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

#include "yolo_ros/3d/temporal_filter.hpp"

#include <algorithm>
#include <array>
#include <cmath>

namespace yolo_ros::depth {

namespace {

void align_quaternion(std::array<double, 4> &q,
                      const std::array<double, 4> &reference) {
  const double dot = q[0] * reference[0] + q[1] * reference[1] +
                     q[2] * reference[2] + q[3] * reference[3];

  if (dot < 0.0) {
    for (double &value : q) {
      value = -value;
    }
  }
}

std::array<double, 4> normalize_quaternion(const std::array<double, 4> &q) {
  const double norm =
      std::sqrt(q[0] * q[0] + q[1] * q[1] + q[2] * q[2] + q[3] * q[3]);

  if (norm < 1e-12) {
    return {1.0, 0.0, 0.0, 0.0};
  }

  return {q[0] / norm, q[1] / norm, q[2] / norm, q[3] / norm};
}

} // namespace

BoxTemporalFilter::BoxTemporalFilter(const FilterParams &params) {
  set_params(params);
}

void BoxTemporalFilter::set_params(const FilterParams &params) {
  params_ = params;
  params_.alpha = std::clamp(params_.alpha, 0.0, 1.0);
  params_.max_jump = std::max(params_.max_jump, 0.0);
  params_.timeout = std::max(params_.timeout, 0.0);
}

void BoxTemporalFilter::reset() { states_.clear(); }

yolo_msgs::msg::BoundingBox3D
BoxTemporalFilter::update(const std::string &id,
                          const yolo_msgs::msg::BoundingBox3D &measurement,
                          double stamp_sec) {
  if (!params_.enable || id.empty() || id == "0") {
    return measurement;
  }

  auto it = states_.find(id);

  if (it == states_.end() ||
      stamp_sec - it->second.last_stamp > params_.timeout) {
    states_[id] = State{measurement, stamp_sec};
    return measurement;
  }

  State &state = it->second;
  const yolo_msgs::msg::BoundingBox3D &previous = state.box;

  const double dx = measurement.center.position.x - previous.center.position.x;
  const double dy = measurement.center.position.y - previous.center.position.y;
  const double dz = measurement.center.position.z - previous.center.position.z;

  if (std::sqrt(dx * dx + dy * dy + dz * dz) > params_.max_jump) {
    // Keep the estimate and do not advance last_stamp: a persistent jump is
    // accepted once the timeout expires.
    return previous;
  }

  const double alpha = params_.alpha;
  yolo_msgs::msg::BoundingBox3D filtered = measurement;
  filtered.center.position.x = alpha * measurement.center.position.x +
                               (1.0 - alpha) * previous.center.position.x;
  filtered.center.position.y = alpha * measurement.center.position.y +
                               (1.0 - alpha) * previous.center.position.y;
  filtered.center.position.z = alpha * measurement.center.position.z +
                               (1.0 - alpha) * previous.center.position.z;
  filtered.size.x =
      alpha * measurement.size.x + (1.0 - alpha) * previous.size.x;
  filtered.size.y =
      alpha * measurement.size.y + (1.0 - alpha) * previous.size.y;
  filtered.size.z =
      alpha * measurement.size.z + (1.0 - alpha) * previous.size.z;

  std::array<double, 4> q_new{
      measurement.center.orientation.w, measurement.center.orientation.x,
      measurement.center.orientation.y, measurement.center.orientation.z};
  const std::array<double, 4> q_old{
      previous.center.orientation.w, previous.center.orientation.x,
      previous.center.orientation.y, previous.center.orientation.z};
  align_quaternion(q_new, q_old);
  const std::array<double, 4> q{alpha * q_new[0] + (1.0 - alpha) * q_old[0],
                                alpha * q_new[1] + (1.0 - alpha) * q_old[1],
                                alpha * q_new[2] + (1.0 - alpha) * q_old[2],
                                alpha * q_new[3] + (1.0 - alpha) * q_old[3]};
  const auto q_norm = normalize_quaternion(q);
  filtered.center.orientation.w = q_norm[0];
  filtered.center.orientation.x = q_norm[1];
  filtered.center.orientation.y = q_norm[2];
  filtered.center.orientation.z = q_norm[3];

  state.box = filtered;
  state.last_stamp = stamp_sec;
  return filtered;
}

} // namespace yolo_ros::depth
