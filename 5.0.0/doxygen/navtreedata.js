/*
 @licstart  The following is the entire license notice for the JavaScript code in this file.

 The MIT License (MIT)

 Copyright (C) 1997-2020 by Dimitri van Heesch

 Permission is hereby granted, free of charge, to any person obtaining a copy of this software
 and associated documentation files (the "Software"), to deal in the Software without restriction,
 including without limitation the rights to use, copy, modify, merge, publish, distribute,
 sublicense, and/or sell copies of the Software, and to permit persons to whom the Software is
 furnished to do so, subject to the following conditions:

 The above copyright notice and this permission notice shall be included in all copies or
 substantial portions of the Software.

 THE SOFTWARE IS PROVIDED "AS IS", WITHOUT WARRANTY OF ANY KIND, EXPRESS OR IMPLIED, INCLUDING
 BUT NOT LIMITED TO THE WARRANTIES OF MERCHANTABILITY, FITNESS FOR A PARTICULAR PURPOSE AND
 NONINFRINGEMENT. IN NO EVENT SHALL THE AUTHORS OR COPYRIGHT HOLDERS BE LIABLE FOR ANY CLAIM,
 DAMAGES OR OTHER LIABILITY, WHETHER IN AN ACTION OF CONTRACT, TORT OR OTHERWISE, ARISING FROM,
 OUT OF OR IN CONNECTION WITH THE SOFTWARE OR THE USE OR OTHER DEALINGS IN THE SOFTWARE.

 @licend  The above is the entire license notice for the JavaScript code in this file
*/
var NAVTREE =
[
  [ "yolo_ros: C++ YOLO for ROS 2", "index.html", [
    [ "yolo_ros", "index.html", "index" ],
    [ "Build", "md_docs_2build.html", [
      [ "Contents", "md_docs_2build.html#contents", null ],
      [ "Prebuilt GPU selection", "md_docs_2build.html#prebuilt-gpu-selection", [
        [ "cuDNN runtime", "md_docs_2build.html#cudnn-runtime", null ],
        [ "CUDA 10 (legacy)", "md_docs_2build.html#cuda-10-legacy", null ],
        [ "TensorRT 10 runtime", "md_docs_2build.html#tensorrt-10-runtime", null ]
      ] ],
      [ "Custom ONNX Runtime", "md_docs_2build.html#custom-onnx-runtime", null ],
      [ "QNN (Hexagon NPU) ONNX Runtime build", "md_docs_2build.html#qnn-hexagon-npu-onnx-runtime-build", null ],
      [ "CoreML (macOS) ONNX Runtime build", "md_docs_2build.html#coreml-macos-onnx-runtime-build", null ],
      [ "Source build knobs", "md_docs_2build.html#source-build-knobs", null ],
      [ "CUDA / TensorRT on aarch64 (Jetson, offline build)", "md_docs_2build.html#cuda--tensorrt-on-aarch64-jetson-offline-build", null ],
      [ "Fast C++-only rebuild loop", "md_docs_2build.html#fast-c-only-rebuild-loop", null ]
    ] ],
    [ "Docker (CPU and CUDA / TensorRT)", "md_docs_2docker.html", [
      [ "CPU image", "md_docs_2docker.html#cpu-image", null ],
      [ "GPU image (CUDA / TensorRT)", "md_docs_2docker.html#gpu-image-cuda--tensorrt", [
        [ "Pinned versions", "md_docs_2docker.html#pinned-versions", null ]
      ] ],
      [ "NVIDIA runtime notes", "md_docs_2docker.html#nvidia-runtime-notes", null ]
    ] ],
    [ "Model export", "md_docs_2models.html", [
      [ "Dynamic-batch export (multi-camera pipelines)", "md_docs_2models.html#dynamic-batch-export-multi-camera-pipelines", null ],
      [ "Download a model from the Hugging Face Hub", "md_docs_2models.html#download-a-model-from-the-hugging-face-hub", null ],
      [ "ReID encoder for BoT-SORT-ReID", "md_docs_2models.html#reid-encoder-for-bot-sort-reid", [
        [ "OSNet (default suggestion, MIT)", "md_docs_2models.html#osnet-default-suggestion-mit", null ],
        [ "FastReID SBS-S50 (Apache-2.0 code, MIT weights via BoT-SORT)", "md_docs_2models.html#fastreid-sbs-s50-apache-20-code-mit-weights-via-bot-sort", null ]
      ] ],
      [ "Qualcomm QNN (Hexagon NPU)", "md_docs_2models.html#qualcomm-qnn-hexagon-npu", null ]
    ] ],
    [ "Benchmark: CPU vs CUDA vs TensorRT", "md_docs_2benchmark.html", null ],
    [ "Multi-camera pipelines", "md_docs_2pipelines.html", [
      [ "One YAML", "md_docs_2pipelines.html#one-yaml", null ],
      [ "Chain semantics", "md_docs_2pipelines.html#chain-semantics", null ],
      [ "Per-camera outputs", "md_docs_2pipelines.html#per-camera-outputs", null ],
      [ "Batching scaling", "md_docs_2pipelines.html#batching-scaling", null ]
    ] ],
    [ "Topics", "topics.html", "topics" ],
    [ "Namespaces", "namespaces.html", [
      [ "Namespace List", "namespaces.html", "namespaces_dup" ],
      [ "Namespace Members", "namespacemembers.html", [
        [ "All", "namespacemembers.html", null ],
        [ "Functions", "namespacemembers_func.html", null ],
        [ "Enumerations", "namespacemembers_enum.html", null ]
      ] ]
    ] ],
    [ "Classes", "annotated.html", [
      [ "Class List", "annotated.html", "annotated_dup" ],
      [ "Class Index", "classes.html", null ],
      [ "Class Hierarchy", "hierarchy.html", "hierarchy" ],
      [ "Class Members", "functions.html", [
        [ "All", "functions.html", "functions_dup" ],
        [ "Functions", "functions_func.html", "functions_func" ],
        [ "Variables", "functions_vars.html", "functions_vars" ],
        [ "Typedefs", "functions_type.html", null ]
      ] ]
    ] ],
    [ "Files", "files.html", [
      [ "File List", "files.html", "files_dup" ],
      [ "File Members", "globals.html", [
        [ "All", "globals.html", null ],
        [ "Functions", "globals_func.html", null ],
        [ "Macros", "globals_defs.html", null ]
      ] ]
    ] ]
  ] ]
];

var NAVTREEINDEX =
[
"annotated.html",
"classyolo__ros_1_1Detect3DPlugin.html#ac8c548bdcbf7e021836199fbe748dd9e",
"classyolo__ros_1_1engine_1_1Model.html#a4b456b67df9b9af667ba329ea728d9a4",
"depth__utils_8hpp.html",
"structyolo__ros_1_1CameraConfig.html#aae3c567625004e8b63976ca8247da7a4",
"structyolo__ros_1_1engine_1_1ProviderConfig.html#aaa699dcc229c5640a280990b1759e50b"
];

const SYNCONMSG = 'click to disable panel synchronization';
const SYNCOFFMSG = 'click to enable panel synchronization';
const LISTOFALLMEMBERS = 'List of all members';