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

#ifndef YOLO_ROS__ENGINE__ORT_COMPAT_HPP_
#define YOLO_ROS__ENGINE__ORT_COMPAT_HPP_

#include <cstddef>
#include <cstdint>
#include <cstdlib>
#include <limits>
#include <memory>
#include <optional>
#include <stdexcept>
#include <string>
#include <vector>

#include "onnxruntime_cxx_api.h"
#include "yolo_ros/engine/provider.hpp"
#include "yolo_ros/utils/logs.hpp"

// ONNX Runtime < 1.12 (the CUDA 10 / legacy path) lacks the V2 provider-option
// APIs and the allocated string/metadata APIs. Everything else in the engine
// compiles unchanged against both generations.
#if ORT_API_VERSION < 12
#define YOLO_ORT_LEGACY 1
#else
#define YOLO_ORT_LEGACY 0
#endif

// YOLO_ORT_LEGACY_HAS_TENSORRT is set by yolo_ros/cmake/yolo_ort.cmake from the
// selected ORT prefix: the factory symbol and the provider library only exist
// in ONNX Runtime 1.6 TensorRT builds, and the header is copied only for them.
// The __has_include chain also finds source-tree and conda layouts; without it
// a system ORT install under /usr/include could mix header generations.
#ifndef YOLO_ORT_LEGACY_HAS_TENSORRT
#define YOLO_ORT_LEGACY_HAS_TENSORRT 0
#endif
#if YOLO_ORT_LEGACY && YOLO_ORT_LEGACY_HAS_TENSORRT
#if defined(__has_include)
#if __has_include("tensorrt_provider_factory.h")
#include "tensorrt_provider_factory.h"
#elif __has_include("onnxruntime/tensorrt_provider_factory.h")
#include "onnxruntime/tensorrt_provider_factory.h"
#elif __has_include(                                                           \
    "onnxruntime/core/providers/tensorrt/tensorrt_provider_factory.h")
#include "onnxruntime/core/providers/tensorrt/tensorrt_provider_factory.h"
#else
#error                                                                         \
    "YOLO_ORT_LEGACY_HAS_TENSORRT is set but tensorrt_provider_factory.h was not found"
#endif
#else
#include "tensorrt_provider_factory.h"
#endif
#endif

// YOLO_ORT_HAS_COREML is set by yolo_ros/cmake/yolo_ort.cmake when the selected
// ONNX Runtime exports the CoreML factory symbol. Prebuilt Linux packages ship
// neither header nor symbol; the macOS package ships both (its packaging copies
// the header for .dylib artifacts). Source builds with --ep coreml and
// conda/system installs may place it under include/onnxruntime/.
#ifndef YOLO_ORT_HAS_COREML
#define YOLO_ORT_HAS_COREML 0
#endif
#if YOLO_ORT_HAS_COREML
#if defined(__has_include)
#if __has_include("coreml_provider_factory.h")
#include "coreml_provider_factory.h"
#elif __has_include("onnxruntime/coreml_provider_factory.h")
#include "onnxruntime/coreml_provider_factory.h"
#elif __has_include(                                                           \
    "onnxruntime/core/providers/coreml/coreml_provider_factory.h")
#include "onnxruntime/core/providers/coreml/coreml_provider_factory.h"
#else
#error "YOLO_ORT_HAS_COREML is set but coreml_provider_factory.h was not found"
#endif
#else
#include "coreml_provider_factory.h"
#endif
#endif

namespace yolo_ros::engine::compat {

/// @brief Input node names of a session, in session order.
inline std::vector<std::string> input_names(const Ort::Session &session) {
  Ort::AllocatorWithDefaultOptions allocator;
  std::vector<std::string> names;
  names.reserve(session.GetInputCount());

  for (std::size_t i = 0; i < session.GetInputCount(); ++i) {
#if YOLO_ORT_LEGACY
    char *name = session.GetInputName(i, allocator);
    names.emplace_back(name == nullptr ? "" : name);
    allocator.Free(name);
#else
    names.emplace_back(session.GetInputNameAllocated(i, allocator).get());
#endif
  }

  return names;
}

/// @brief Output node names of a session, in session order.
inline std::vector<std::string> output_names(const Ort::Session &session) {
  Ort::AllocatorWithDefaultOptions allocator;
  std::vector<std::string> names;
  names.reserve(session.GetOutputCount());

  for (std::size_t i = 0; i < session.GetOutputCount(); ++i) {
#if YOLO_ORT_LEGACY
    char *name = session.GetOutputName(i, allocator);
    names.emplace_back(name == nullptr ? "" : name);
    allocator.Free(name);
#else
    names.emplace_back(session.GetOutputNameAllocated(i, allocator).get());
#endif
  }

  return names;
}

/// @brief Look up an ONNX custom metadata value; nullopt when absent.
inline std::optional<std::string>
lookup_metadata(const Ort::ModelMetadata &metadata, const char *key) {
  Ort::AllocatorWithDefaultOptions allocator;
#if YOLO_ORT_LEGACY
  char *value = metadata.LookupCustomMetadataMap(key, allocator);

  if (value == nullptr) {
    return std::nullopt;
  }

  std::string result(value);
  allocator.Free(value);
  return result;
#else
  auto value = metadata.LookupCustomMetadataMapAllocated(key, allocator);

  if (!value) {
    return std::nullopt;
  }

  return std::string(value.get());
#endif
}

/// @brief Keys of the ONNX custom metadata map.
inline std::vector<std::string>
metadata_keys(const Ort::ModelMetadata &metadata) {
  Ort::AllocatorWithDefaultOptions allocator;
  std::vector<std::string> keys;
#if YOLO_ORT_LEGACY
  int64_t count = 0;
  char **raw = metadata.GetCustomMetadataMapKeys(allocator, count);

  if (raw == nullptr) {
    return keys;
  }

  keys.reserve(static_cast<std::size_t>(count));

  for (int64_t i = 0; i < count; ++i) {
    keys.emplace_back(raw[i] == nullptr ? "" : raw[i]);
    allocator.Free(raw[i]);
  }

  allocator.Free(raw);
#else
  for (const auto &key :
       metadata.GetCustomMetadataMapKeysAllocated(allocator)) {
    keys.emplace_back(key.get());
  }
#endif
  return keys;
}

/// @brief ONNX Runtime version string (e.g. "1.6.0").
inline std::string version_string() {
#if YOLO_ORT_LEGACY
  return OrtGetApiBase()->GetVersionString();
#else
  return Ort::GetVersionString();
#endif
}

/// @brief Append the CUDA execution provider with the options supported by the
/// linked ONNX Runtime generation.
inline void append_cuda_provider(Ort::SessionOptions &options,
                                 const ProviderConfig &config) {
#if YOLO_ORT_LEGACY
  OrtCUDAProviderOptions legacy{};
  legacy.device_id = config.device_id;
  legacy.cuda_mem_limit = std::numeric_limits<std::size_t>::max();
  legacy.arena_extend_strategy = 1; // kSameAsRequested
  legacy.cudnn_conv_algo_search = EXHAUSTIVE;
  legacy.do_copy_in_default_stream = 1;
  options.AppendExecutionProvider_CUDA(legacy);
#else
  OrtCUDAProviderOptionsV2 *raw_cuda_options = nullptr;
  Ort::ThrowOnError(Ort::GetApi().CreateCUDAProviderOptions(&raw_cuda_options));
  const auto cuda_deleter = [](OrtCUDAProviderOptionsV2 *ptr) {
    if (ptr != nullptr) {
      Ort::GetApi().ReleaseCUDAProviderOptions(ptr);
    }
  };
  std::unique_ptr<OrtCUDAProviderOptionsV2, decltype(cuda_deleter)>
      cuda_options(raw_cuda_options, cuda_deleter);

  const std::string device_id = std::to_string(config.device_id);
  std::vector<const char *> keys = {"device_id", "arena_extend_strategy",
                                    "cudnn_conv_algo_search",
                                    "cudnn_conv_use_max_workspace"};
  std::vector<const char *> values = {device_id.c_str(), "kSameAsRequested",
                                      "EXHAUSTIVE", "1"};

  if (config.cuda_graph_enable) {
    keys.push_back("enable_cuda_graph");
    values.push_back("1");
  }

  Ort::ThrowOnError(Ort::GetApi().UpdateCUDAProviderOptions(
      cuda_options.get(), keys.data(), values.data(), keys.size()));
  options.AppendExecutionProvider_CUDA_V2(*cuda_options);
#endif
}

/// @brief Append the TensorRT execution provider. TensorRT 7.1 is appended
/// through the ONNX Runtime 1.6 API when this build has the provider; otherwise
/// the refusal throws and the provider chain falls through to CUDA. Modern
/// ONNX Runtime builds use the V2 provider options.
inline void append_tensorrt_provider(Ort::SessionOptions &options,
                                     const ProviderConfig &config) {
#if YOLO_ORT_LEGACY
#if YOLO_ORT_LEGACY_HAS_TENSORRT
  setenv("ORT_TENSORRT_FP16_ENABLE", config.trt_fp16_enable ? "1" : "0", 1);
  const bool cache_enabled =
      config.trt_engine_cache_enable && !config.trt_engine_cache_path.empty();
  setenv("ORT_TENSORRT_ENGINE_CACHE_ENABLE", cache_enabled ? "1" : "0", 1);
  if (cache_enabled) {
    setenv("ORT_TENSORRT_CACHE_PATH", config.trt_engine_cache_path.c_str(), 1);
  } else {
    unsetenv("ORT_TENSORRT_CACHE_PATH");
  }
  Ort::ThrowOnError(OrtSessionOptionsAppendExecutionProvider_Tensorrt(
      static_cast<OrtSessionOptions *>(options), config.device_id));
#else
  (void)options;
  (void)config;
  throw std::runtime_error(
      "This ONNX Runtime 1.6 build has no TensorRT EP; drop --no-tensorrt "
      "(or rebuild ONNX Runtime with --use_tensorrt)");
#endif
#else
  OrtTensorRTProviderOptionsV2 *raw_trt_options = nullptr;
  Ort::ThrowOnError(
      Ort::GetApi().CreateTensorRTProviderOptions(&raw_trt_options));
  const auto trt_deleter = [](OrtTensorRTProviderOptionsV2 *ptr) {
    if (ptr != nullptr) {
      Ort::GetApi().ReleaseTensorRTProviderOptions(ptr);
    }
  };
  std::unique_ptr<OrtTensorRTProviderOptionsV2, decltype(trt_deleter)>
      trt_options(raw_trt_options, trt_deleter);

  const std::string device_id = std::to_string(config.device_id);
  const std::string fp16 = config.trt_fp16_enable ? "1" : "0";
  const bool cache_enabled =
      config.trt_engine_cache_enable && !config.trt_engine_cache_path.empty();
  const std::string cache_enable = cache_enabled ? "1" : "0";
  std::vector<const char *> keys = {"device_id", "trt_fp16_enable",
                                    "trt_engine_cache_enable"};
  std::vector<const char *> values = {device_id.c_str(), fp16.c_str(),
                                      cache_enable.c_str()};

  if (cache_enabled) {
    keys.push_back("trt_engine_cache_path");
    values.push_back(config.trt_engine_cache_path.c_str());
  }

  Ort::ThrowOnError(Ort::GetApi().UpdateTensorRTProviderOptions(
      trt_options.get(), keys.data(), values.data(), keys.size()));
  options.AppendExecutionProvider_TensorRT_V2(*trt_options);
#endif
}

/// @brief Append the QNN execution provider. The generic provider-options
/// overload and the QNN EP itself are absent from the ONNX Runtime 1.6 CUDA 10
/// legacy build, so this refuses there and the provider chain falls through to
/// CPU.
inline void append_qnn_provider(Ort::SessionOptions &options,
                                const ProviderConfig &config) {
#if YOLO_ORT_LEGACY
  (void)options;
  (void)config;
  throw std::runtime_error(
      "QNN requires ONNX Runtime >= 1.15; this build uses " + version_string());
#else
  if (config.qnn_context_cache_enable &&
      !config.qnn_context_cache_path.empty()) {
    options.AddConfigEntry("ep.context_enable", "1");
    options.AddConfigEntry("ep.context_file_path",
                           config.qnn_context_cache_path.c_str());
    options.AddConfigEntry("ep.context_embed_mode", "1");
  }

  options.AppendExecutionProvider("QNN", qnn_provider_options(config));
#endif
}

/// @brief Append the CoreML execution provider. CoreML is macOS-only and the
/// legacy ONNX Runtime 1.6 build has no CoreML provider, so this refuses there
/// and the provider chain falls through to CPU.
inline void append_coreml_provider(Ort::SessionOptions &options,
                                   const ProviderConfig &config) {
#if YOLO_ORT_LEGACY
  (void)options;
  (void)config;
  throw std::runtime_error(
      "CoreML requires ONNX Runtime >= 1.12; this build uses " +
      version_string());
#else
#if YOLO_ORT_HAS_COREML
  uint32_t flags = 0;

  if (config.coreml_use_cpu_only) {
    flags |= COREML_FLAG_USE_CPU_ONLY;
  }
  if (config.coreml_enable_on_subgraph) {
    flags |= COREML_FLAG_ENABLE_ON_SUBGRAPH;
  }
  if (config.coreml_only_enable_device_with_ane) {
    flags |= COREML_FLAG_ONLY_ENABLE_DEVICE_WITH_ANE;
  }
  if (config.coreml_only_allow_static_input_shapes) {
#if ORT_API_VERSION >= 16
    flags |= COREML_FLAG_ONLY_ALLOW_STATIC_INPUT_SHAPES;
#else
    YOLO_LOG_ERROR("Ignoring coreml.only_allow_static_input_shapes: "
                   "requires ONNX Runtime >= 1.16");
#endif
  }
#if ORT_API_VERSION >= 18
  if (config.coreml_create_mlprogram) {
    flags |= COREML_FLAG_CREATE_MLPROGRAM;
  }
#endif
  if (config.coreml_use_cpu_and_gpu) {
#if ORT_API_VERSION >= 20
    flags |= COREML_FLAG_USE_CPU_AND_GPU;
#else
    YOLO_LOG_ERROR("Ignoring coreml.use_cpu_and_gpu: "
                   "requires ONNX Runtime >= 1.20");
#endif
  }

  Ort::ThrowOnError(OrtSessionOptionsAppendExecutionProvider_CoreML(
      static_cast<OrtSessionOptions *>(options), flags));
#else
  (void)options;
  (void)config;
  throw std::runtime_error(
      "This ONNX Runtime build has no CoreML execution provider; rebuild "
      "with --ep coreml");
#endif
#endif
}

} // namespace yolo_ros::engine::compat

#endif // YOLO_ROS__ENGINE__ORT_COMPAT_HPP_
