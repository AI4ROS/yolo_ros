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

#include "yolo_ros/plugins/detect_3d_plugin.hpp"

#include <algorithm>
#include <chrono>
#include <memory>
#include <optional>
#include <string>
#include <tuple>
#include <utility>
#include <vector>

#include <opencv2/core.hpp>

#include "geometry_msgs/msg/transform_stamped.hpp"
#include "pluginlib/class_list_macros.hpp"
#include "rclcpp/logging.hpp"
#include "rclcpp/qos.hpp"
#include "rclcpp/time.hpp"

#if __has_include("tf2/exceptions.hpp")
#include "tf2/exceptions.hpp"
#else
#include "tf2/exceptions.h"
#endif

#if __has_include("tf2/time.hpp")
#include "tf2/time.hpp"
#else
#include "tf2/time.h"
#endif

namespace yolo_ros {

void Detect3DPlugin::declare_params(rclcpp_lifecycle::LifecycleNode &node,
                                    const std::string &prefix) {
  node.declare_parameter<std::string>(prefix + "target_frame", "base_link");
  node.declare_parameter<int>(prefix + "depth.units_divisor", 1000);
  node.declare_parameter<bool>(prefix + "orientation.enable", false);
  node.declare_parameter<int>(prefix + "orientation.min_seg_points", 20);
  // Opt-in until the design spec's full acceptance suite holds on real scenes.
  node.declare_parameter<bool>(prefix + "cluster.enable", false);
  node.declare_parameter<std::string>(prefix + "cluster.method", "soft");
  node.declare_parameter<double>(prefix + "cluster.tolerance", 0.05);
  node.declare_parameter<double>(prefix + "cluster.depth_band", 0.40);
  node.declare_parameter<int>(prefix + "cluster.min_points", 20);
  node.declare_parameter<double>(prefix + "cluster.confidence", 0.25);
  node.declare_parameter<int>(prefix + "cluster.dbscan_min_samples", 8);
  node.declare_parameter<double>(prefix + "cluster.voxel_size", 0.05);
  node.declare_parameter<bool>(prefix + "filter.enable", true);
  node.declare_parameter<double>(prefix + "filter.alpha", 0.5);
  node.declare_parameter<double>(prefix + "filter.max_jump", 1.0);
  node.declare_parameter<double>(prefix + "filter.timeout", 2.0);
}

void Detect3DPlugin::get_params(const rclcpp_lifecycle::LifecycleNode &node,
                                const std::string &prefix) {
  node.get_parameter(prefix + "target_frame", this->target_frame_);
  node.get_parameter(prefix + "depth.units_divisor",
                     this->depth_image_units_divisor_);
  node.get_parameter(prefix + "orientation.enable", this->enable_orientation_);
  node.get_parameter(prefix + "orientation.min_seg_points",
                     this->min_seg_points_for_orientation_);

  node.get_parameter(prefix + "cluster.enable", this->isolation_params_.enable);
  node.get_parameter(prefix + "cluster.method", this->isolation_params_.method);
  node.get_parameter(prefix + "cluster.tolerance",
                     this->isolation_params_.tolerance);
  node.get_parameter(prefix + "cluster.depth_band",
                     this->isolation_params_.depth_band);
  node.get_parameter(prefix + "cluster.min_points",
                     this->isolation_params_.min_points);
  node.get_parameter(prefix + "cluster.confidence",
                     this->isolation_params_.confidence);
  node.get_parameter(prefix + "cluster.dbscan_min_samples",
                     this->isolation_params_.dbscan_min_samples);
  node.get_parameter(prefix + "cluster.voxel_size",
                     this->isolation_params_.voxel_size);

  // Defensive validation of values that the isolation module would otherwise
  // clamp internally: keep the parameter in range so the effective setting is
  // visible in `ros2 param get`, and warn once on a typo instead of silently
  // running `soft`.
  this->isolation_params_.confidence =
      std::clamp(this->isolation_params_.confidence, 0.0, 1.0);

  const std::string &method = this->isolation_params_.method;

  if (method != "soft" && method != "euclidean" && method != "dbscan" &&
      method != "voxel") {
    RCLCPP_WARN_ONCE(node.get_logger(),
                     "unknown cluster.method '%s'; falling back to soft",
                     method.c_str());
  }

  yolo_ros::depth::FilterParams filter_params;
  node.get_parameter(prefix + "filter.enable", filter_params.enable);
  node.get_parameter(prefix + "filter.alpha", filter_params.alpha);
  node.get_parameter(prefix + "filter.max_jump", filter_params.max_jump);
  node.get_parameter(prefix + "filter.timeout", filter_params.timeout);
  this->temporal_filter_.set_params(filter_params);
}

bool Detect3DPlugin::setup(PluginContext &ctx) {
  this->context_ = std::make_unique<PluginContext>(PluginContext{ctx});
  this->cameras_.clear();
  // Drop per-track PCA sign caches from a previous configure so stale track
  // ids cannot influence a fresh pipeline.
  this->orientation_states_.clear();
  // Likewise forget every temporal-filter state from a previous configure.
  this->temporal_filter_.reset();

  for (const auto &camera : ctx.cameras) {
    if (!camera.has_depth) {
      RCLCPP_ERROR(ctx.logger, "plugin '%s': camera '%s' has no depth",
                   ctx.name.c_str(), camera.name.c_str());
      return false;
    }

    CameraStream stream;
    stream.name = camera.name;
    stream.output_channel = this->output_channel(camera.name);
    stream.sync = std::make_unique<
        ChannelSync<CameraFrame, yolo_msgs::msg::DetectionArray>>(
        ctx.blackboard,
        std::vector<std::string>{camera.frame_channel, camera.input_channel},
        10);
    ctx.blackboard.declare_channel<yolo_msgs::msg::DetectionArray>(
        stream.output_channel);
    ctx.topics.expose<yolo_msgs::msg::DetectionArray>(
        stream.output_channel, stream.output_channel, rclcpp::QoS(10),
        ctx.name);
    this->cameras_.push_back(std::move(stream));
  }

  return !this->cameras_.empty();
}

bool Detect3DPlugin::activate() { return true; }

void Detect3DPlugin::deactivate() {}

void Detect3DPlugin::run(const std::atomic<bool> &stop) {
  while (!stop.load()) {
    bool processed_any = false;

    for (auto &camera : this->cameras_) {
      ChannelSync<CameraFrame, yolo_msgs::msg::DetectionArray>::Result matched;

      // Non-blocking single drain per camera: blocking here would add the
      // per-camera timeout to every sweep (N cameras x ~10 ms).
      if (!camera.sync->next(matched, std::chrono::milliseconds(0))) {
        continue;
      }

      processed_any = true;
      const auto &frame = std::get<0>(matched);
      const auto &detections_msg = std::get<1>(matched);

      yolo_msgs::msg::DetectionArray new_detections_msg;
      new_detections_msg.header = detections_msg->header;
      new_detections_msg.detections =
          this->process_detections(camera.name, frame, detections_msg,
                                   this->orientation_states_[camera.name]);
      this->context_->blackboard.publish<yolo_msgs::msg::DetectionArray>(
          camera.output_channel,
          std::make_shared<yolo_msgs::msg::DetectionArray>(new_detections_msg));
    }

    // One idle wait per full sweep keeps the latency independent of the
    // camera count; a sweep that matched skips it to drain the backlog.
    if (!processed_any) {
      this->context_->blackboard.wait_for_activity(
          std::chrono::milliseconds(10));
    }
  }
}

std::vector<yolo_msgs::msg::Detection> Detect3DPlugin::process_detections(
    const std::string &camera_name,
    const std::shared_ptr<const CameraFrame> &frame,
    const yolo_msgs::msg::DetectionArray::ConstSharedPtr &detections_msg,
    yolo_ros::depth::OrientationState &orientation_state) {
  std::vector<yolo_msgs::msg::Detection> new_detections;

  if (detections_msg->detections.empty()) {
    return new_detections;
  }

  // Passthrough depth view preserving the source encoding: 16UC1 raw units
  // (depth_utils divides them by depth.units_divisor below) or 32FC1
  // metres (already metric, so depth_utils ignores the divisor), like the
  // Python node's "passthrough" encoding.
  const cv::Mat depth_image = frame->depth_image();

  if (depth_image.empty() || !frame->depth_info) {
    return new_detections;
  }

  // The 2D boxes and mask polygons are expressed in RGB pixels. Directly
  // indexing a differently sized depth image would silently produce wrong 3D
  // boxes, so require an aligned depth image (same resolution as RGB).
  if (frame->rgb != nullptr &&
      (depth_image.cols != static_cast<int>(frame->rgb->width) ||
       depth_image.rows != static_cast<int>(frame->rgb->height))) {
    RCLCPP_WARN_ONCE(
        this->context_->logger,
        "depth image is %dx%d but the RGB image is %ux%u; 3D lifting requires "
        "an aligned depth image with the same resolution",
        depth_image.cols, depth_image.rows, frame->rgb->width,
        frame->rgb->height);
    return new_detections;
  }

  // The intrinsics must describe the depth image being sampled.
  if (frame->depth_info->width != 0 && frame->depth_info->height != 0 &&
      (frame->depth_info->width != static_cast<uint32_t>(depth_image.cols) ||
       frame->depth_info->height != static_cast<uint32_t>(depth_image.rows))) {
    RCLCPP_WARN_ONCE(
        this->context_->logger,
        "depth CameraInfo is %ux%u but the depth image is %dx%d; 3D lifting "
        "requires matching intrinsics",
        frame->depth_info->width, frame->depth_info->height, depth_image.cols,
        depth_image.rows);
    return new_detections;
  }

  // The 3D points are expressed in the depth camera frame, which is the frame
  // of the depth image/CameraInfo, not necessarily the RGB header frame.
  std::string source_frame = frame->depth_info->header.frame_id;

  if (source_frame.empty() && frame->depth) {
    source_frame = frame->depth->header.frame_id;
  }

  if (source_frame.empty()) {
    source_frame = frame->header.frame_id;
  }

  auto transform =
      this->get_transform(source_frame, frame->depth_info->header.stamp);

  if (!transform) {
    return new_detections;
  }

  const double stamp_sec =
      rclcpp::Time(frame->depth_info->header.stamp).seconds();

  for (const auto &detection : detections_msg->detections) {
    auto bbox3d = yolo_ros::depth::convert_bb_to_3d(
        depth_image, *frame->depth_info, detection,
        this->depth_image_units_divisor_,
        {this->enable_orientation_, this->min_seg_points_for_orientation_},
        &orientation_state, this->isolation_params_);

    if (!bbox3d) {
      continue;
    }

    yolo_msgs::msg::Detection new_detection = detection;
    auto transformed = yolo_ros::depth::transform_3d_box(
        *bbox3d, transform->first, transform->second);
    transformed.frame_id = this->target_frame_;

    // Smooth in target_frame, keyed by camera + track id, so cameras never
    // share state. Untracked detections ("0"/empty) bypass filtering; they
    // must not share state under the composite key.
    if (detection.id.empty() || detection.id == "0") {
      new_detection.bbox3d = transformed;
    } else {
      new_detection.bbox3d = this->temporal_filter_.update(
          camera_name + ":" + detection.id, transformed, stamp_sec);
    }

    new_detections.push_back(new_detection);

    if (!detection.keypoints.data.empty()) {
      auto keypoints3d = yolo_ros::depth::convert_keypoints_to_3d(
          depth_image, *frame->depth_info, detection,
          this->depth_image_units_divisor_);
      keypoints3d = yolo_ros::depth::transform_3d_keypoints(
          keypoints3d, transform->first, transform->second);
      keypoints3d.frame_id = this->target_frame_;
      new_detections.back().keypoints3d = keypoints3d;
    }
  }

  return new_detections;
}

std::optional<std::pair<std::array<double, 3>, std::array<double, 4>>>
Detect3DPlugin::get_transform(const std::string &frame_id,
                              const builtin_interfaces::msg::Time &stamp) {
  if (this->context_ == nullptr || this->context_->tf_buffer == nullptr) {
    return std::nullopt;
  }

  geometry_msgs::msg::TransformStamped transform;

  try {
    // Prefer the transform at the depth sample time so a moving camera is
    // handled correctly. A zero stamp is treated as "latest" by tf2.
    transform = this->context_->tf_buffer->lookupTransform(
        this->target_frame_, frame_id, rclcpp::Time(stamp));
  } catch (const tf2::TransformException &) {
    try {
      // Fall back to the latest available transform (the historical behaviour)
      // when the buffer has no sample at the requested time.
      transform = this->context_->tf_buffer->lookupTransform(
          this->target_frame_, frame_id, tf2::TimePointZero);
    } catch (const tf2::TransformException &ex) {
      RCLCPP_ERROR(this->context_->logger, "Could not transform: %s",
                   ex.what());
      return std::nullopt;
    }
  }

  std::array<double, 3> translation{transform.transform.translation.x,
                                    transform.transform.translation.y,
                                    transform.transform.translation.z};
  std::array<double, 4> rotation{
      transform.transform.rotation.w, transform.transform.rotation.x,
      transform.transform.rotation.y, transform.transform.rotation.z};

  return std::make_pair(translation, rotation);
}

} // namespace yolo_ros

PLUGINLIB_EXPORT_CLASS(yolo_ros::Detect3DPlugin, yolo_ros::Plugin)
