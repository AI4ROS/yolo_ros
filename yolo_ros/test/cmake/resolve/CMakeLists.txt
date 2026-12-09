# Copyright (c) 2026 Alejandro González Cantón
# SPDX-License-Identifier: MIT

# Configure-mode checks for the parts of yolo_ort.cmake that need real CMake
# targets: imported-target resolution and the link-list rewrite.
cmake_minimum_required(VERSION 3.10)
project(yolo_ort_resolve_test NONE)

if(NOT YOLO_ORT_MODULE)
  message(FATAL_ERROR "YOLO_ORT_MODULE must point at cmake/yolo_ort.cmake")
endif()
include("${YOLO_ORT_MODULE}")

if(APPLE)
  set(_name "libonnxruntime.dylib")
else()
  set(_name "libonnxruntime.so")
endif()

set(_tree "${CMAKE_CURRENT_BINARY_DIR}/tree")
file(MAKE_DIRECTORY "${_tree}/include" "${_tree}/lib")
file(WRITE "${_tree}/lib/${_name}" "")
file(WRITE "${_tree}/lib/libonnxruntime_providers_tensorrt.so" "")

# 1. Vendored layout: prefix comes from the exported include directory.
set(yolo_onnxruntime_vendor_INCLUDE_DIRS "${_tree}/include")
yolo_ort_resolve_library(_lib)
if(NOT _lib STREQUAL "${_tree}/lib/${_name}")
  message(FATAL_ERROR "vendored layout not resolved: '${_lib}'")
endif()

# 2. Installed package exported with a NOCONFIG location (conda/system):
#    IMPORTED_LOCATION and IMPORTED_LOCATION_RELEASE are both unset, and the
#    vendor package exports no include dirs in NEVER_VENDOR mode.
set(yolo_onnxruntime_vendor_INCLUDE_DIRS "")
add_library(onnxruntime::onnxruntime SHARED IMPORTED)
set_target_properties(onnxruntime::onnxruntime PROPERTIES
  IMPORTED_CONFIGURATIONS NOCONFIG
  IMPORTED_LOCATION_NOCONFIG "${_tree}/lib/${_name}")
yolo_ort_resolve_library(_lib)
if(NOT _lib STREQUAL "${_tree}/lib/${_name}")
  message(FATAL_ERROR "NOCONFIG imported target not resolved: '${_lib}'")
endif()

# 3. Wrapper target whose location lives on the target it links.
add_library(yolo_ort_wrapper INTERFACE IMPORTED)
set_property(TARGET yolo_ort_wrapper PROPERTY
  INTERFACE_LINK_LIBRARIES onnxruntime::onnxruntime)
yolo_ort_resolve_library(_wrapper_lib)
if(NOT _wrapper_lib STREQUAL "${_tree}/lib/${_name}")
  message(FATAL_ERROR "one-level wrapper not resolved: '${_wrapper_lib}'")
endif()

# 4. The rewrite keeps target entries (their include dirs are what make the
#    conda build find onnxruntime_cxx_api.h) and replaces plain name entries.
set(yolo_onnxruntime_vendor_LIBRARIES onnxruntime::onnxruntime)
yolo_ort_link_libraries(_libraries "${_lib}" "${yolo_onnxruntime_vendor_LIBRARIES}")
list(FIND _libraries "onnxruntime::onnxruntime" _index)
if(_index EQUAL -1)
  message(FATAL_ERROR "the imported target was dropped: '${_libraries}'")
endif()

set(yolo_onnxruntime_vendor_LIBRARIES onnxruntime otherlib)
yolo_ort_link_libraries(_libraries "${_lib}" "${yolo_onnxruntime_vendor_LIBRARIES}")
list(FIND _libraries "onnxruntime" _plain)
list(FIND _libraries "${_lib}" _resolved)
list(FIND _libraries "otherlib" _other)
if(NOT _plain EQUAL -1 OR _resolved EQUAL -1 OR _other EQUAL -1)
  message(FATAL_ERROR "plain library name not replaced: '${_libraries}'")
endif()

message(STATUS "yolo_ort resolve/link OK")
