# Installation

The node builds as a standard ROS 2 `colcon` workspace. ONNX Runtime 1.20.0 is downloaded automatically by `yolo_onnxruntime_vendor` at configure time — the Linux CPU tarball by default, the Linux GPU tarball with `-DONNX_GPU=ON`, and the macOS tarball on Apple hosts — so the runtime is not something you install by hand. The macOS package includes the CoreML execution provider, so no source build is needed: select it with `provider: coreml` (see [CoreML provider parameters](parameters.md#coreml-provider-parameters-provider-coreml)). A source build with `--ep coreml` remains available for custom versions or offline installs (see the [build guide](build.md#coreml-macos-onnx-runtime-build)).

All workspace builds enable position-independent code (`-DCMAKE_POSITION_INDEPENDENT_CODE=ON`) because the static `huggingface_hub_cpp` library is linked into the shared `yolo_ros` libraries.

Prerequisites and checkout, common to every backend:

```shell
# Clone this repo
cd ~/ros2_ws/src
git clone https://github.com/mgonzs13/yolo_ros.git

# Import source dependencies
cd ~/ros2_ws
vcs import src < src/yolo_ros/dependencies.repos

# Install rosdep dependencies
cd ~/ros2_ws
rosdep install --from-paths src --ignore-src -r -y
```

## CPU (x64, arm64 and aarch64)

```shell
colcon build --symlink-install --cmake-args -DCMAKE_POSITION_INDEPENDENT_CODE=ON
source install/setup.bash
```

`yolo_onnxruntime_vendor` downloads the prebuilt ONNX Runtime for the host (Linux x86_64/aarch64 or macOS arm64/x86_64) and the node runs on the CPU execution provider — no CUDA or cuDNN required.

## CoreML (macOS)

```shell
colcon build --symlink-install --cmake-args -DCMAKE_POSITION_INDEPENDENT_CODE=ON
source install/setup.bash
```

On macOS, `yolo_onnxruntime_vendor` downloads the official `onnxruntime-osx-<arch>` package, which includes the CoreML execution provider, so no source build is required. The default `provider: auto` tries CoreML before CPU when CUDA is unavailable. Use `provider: coreml` to request it explicitly. See [CoreML provider parameters](parameters.md#coreml-provider-parameters-provider-coreml) for the tuning flags, and the [build guide](build.md#coreml-macos-onnx-runtime-build) if you need a custom version or an offline install.

## CUDA / TensorRT (x64)

The vendor package detects the CUDA major and downloads the matching ONNX Runtime GPU build, which needs the cuDNN major shown:

| CUDA      | ONNX Runtime | cuDNN |
| --------- | ------------ | ----- |
| 10 (10.2) | 1.6.0        | 8     |
| 11        | 1.18.0       | 8     |
| 12        | 1.20.0       | 9     |
| 13        | 1.28.0       | 9     |

```shell
# Scripted: detects CUDA + Ubuntu, installs the matching cuDNN, runs ldconfig
# and verifies it (--tensorrt for the TensorRT EP, --ubuntu 2004|2204|2404 to
# override the detected release, --dry-run to preview).
sudo yolo_onnxruntime_vendor/scripts/install_gpu_deps.sh

colcon build --symlink-install --cmake-args -DCMAKE_POSITION_INDEPENDENT_CODE=ON -DONNX_GPU=ON
source install/setup.bash
```

Or manually (only add the keyring when apt does not know `libcudnn9-*`, e.g. systems set up from a local `cuda-repo-*` archive; use the URL matching your Ubuntu release — `ubuntu2004` / `ubuntu2204` / `ubuntu2404`):

```shell
wget https://developer.download.nvidia.com/compute/cuda/repos/ubuntu2404/x86_64/cuda-keyring_1.1-1_all.deb
sudo dpkg -i cuda-keyring_1.1-1_all.deb
sudo apt-get update

# cuDNN matching the detected CUDA major. The -dev package is recommended:
# ONNX Runtime 1.6/1.18 link libcudnn.so.8 directly and 1.20 links
# libcudnn.so.9, while 1.28 resolves it at run time (probing libcudnn.so.9,
# then libcudnn.so).
sudo apt-get install libcudnn9-dev-cuda-13   # CUDA 13; libcudnn9-dev-cuda-12 for CUDA 12; libcudnn8-dev for CUDA 10/11
sudo ldconfig
```

If startup reports `Using execution provider: cpu`, or the CUDA provider fails with `cuDNN is unavailable or disabled ... dlopen failed for libcudnn.so`, the runtime libraries are missing or the wrong major — install the cuDNN matching the table (cuDNN 8 for CUDA 10/11, cuDNN 9 for CUDA 12/13, with the CUDA-major-specific package).

For `provider: tensorrt`, the modern prebuilt ONNX Runtime builds need the TensorRT **10** runtime (`libnvinfer.so.10`, `libnvonnxparser.so.10`): install `libnvinfer10` and `libnvonnxparsers10`, or run the script with `--tensorrt`. The `tensorrt` meta package may point at a newer major (TensorRT 11) and will not satisfy it; in that case the provider logs `Failed to load library .../libonnxruntime_providers_tensorrt.so ... libnvinfer.so.10: cannot open shared object file` and `provider: tensorrt` falls back to CUDA. The x64 prebuilt ONNX Runtime 1.6 GPU tarball is CUDA-only; the aarch64 source build described in the [build guide](build.md#cuda-10-legacy) adds the TensorRT 7.1 provider, which uses the JetPack TensorRT 7.1 runtime (`libnvinfer.so.7`, `libnvonnxparsers.so.7`) instead of the TensorRT 10 packages.

`-DONNX_GPU=ON` detects the CUDA major (`CUDA_VERSION` env, `$CUDA_HOME/version.json`, `/usr/local/cuda*/version.json`, then `nvcc`) and downloads the matching ONNX Runtime GPU build with its cuDNN major; the host also needs an NVIDIA driver and the same CUDA series at run time. Override the selection with `-DONNX_CUDA_MAJOR=10|11|12|13`, `-DONNXRUNTIME_VERSION=...`, `-DONNX_GPU_SUFFIX=...` or a full `-DONNXRUNTIME_URL=...`. TensorRT is opt-in: the default `provider: auto` runs on the CUDA execution provider and falls back to CPU; set `provider: tensorrt` to prefer the TensorRT EP (TensorRT → CUDA → CPU) when it is installed. `provider` and `device` are chosen at runtime — see [Parameters](parameters.md). The prebuilt GPU tarballs are x64-only and cover only the table above; on aarch64 or for any other CUDA/cuDNN combination build from source (see the [build guide](build.md)).

CUDA 10.2 (JetPack 4 / old drivers) is supported on ROS 2 Galactic through ONNX Runtime 1.6.0. On aarch64 the source build provides CUDA + TensorRT 7.1; the x64 prebuilt GPU tarball is CUDA-only. CUDA Graph is unavailable on this path. See the [build guide](build.md#cuda-10-legacy).

## QNN (Hexagon NPU, VENTUNO Q)

The QNN execution provider is **not in the prebuilt ONNX Runtime**, so it always needs a source build. On the VENTUNO Q: install the board's QAIRT packages, build ONNX Runtime with `--ep qnn` and point colcon at the prefix — details, version notes and troubleshooting are in the [QNN build guide](build.md#qnn-hexagon-npu-onnx-runtime-build):

```shell
sudo apt install qairt-libs qairt-dsp-binaries qairt-headers

yolo_onnxruntime_vendor/scripts/build_ort_from_source.sh 1.28.0 --ep qnn --qnn-home /usr
colcon build --symlink-install \
    --cmake-args -DCMAKE_POSITION_INDEPENDENT_CODE=ON \
    -DONNXRUNTIME_ROOT=$PWD/src/yolo_ros/yolo_onnxruntime_vendor/ort-1.28.0
```

Then export a QNN model with Ultralytics (`model.export(format="qnn", name="iq-8275")`) and launch the Hexagon NPU preset (`config/yolo_qnn.yaml`) — see the [QNN model guide](models.md#qualcomm-qnn-hexagon-npu).

Launch from the workspace root so relative source paths resolve.
