# Copyright (c) 2026 Alejandro González Cantón
# SPDX-License-Identifier: MIT

# Checks the pure probe logic of cmake/yolo_ort.cmake (no ORT needed).
include("${CMAKE_CURRENT_LIST_DIR}/../../cmake/yolo_ort.cmake")
include("${CMAKE_CURRENT_LIST_DIR}/../../cmake/yolo_ort.cmake") # include-once

yolo_ort_symbol_in_output(match
  "0000000000123456 T OrtSessionOptionsAppendExecutionProvider_CoreML\n"
  OrtSessionOptionsAppendExecutionProvider_CoreML)
if(NOT match)
  message(FATAL_ERROR "expected the CoreML factory to match")
endif()

yolo_ort_symbol_in_output(no_match
  "0000000000123456 T OrtSessionOptionsAppendExecutionProvider_CUDA\n"
  OrtSessionOptionsAppendExecutionProvider_CoreML)
if(no_match)
  message(FATAL_ERROR "CoreML must not match a CUDA-only symbol table")
endif()

yolo_ort_symbol_in_output(empty "" OrtSessionOptionsAppendExecutionProvider_CoreML)
if(empty)
  message(FATAL_ERROR "empty nm output must not match")
endif()

yolo_ort_has_symbol(no_lib OrtSessionOptionsAppendExecutionProvider_CoreML "")
if(no_lib)
  message(FATAL_ERROR "probe without a library must report false")
endif()

message(STATUS "yolo_ort probe logic OK")

# Configure-mode checks for the target/link-list paths, which cannot be
# exercised in script mode.
execute_process(
  COMMAND ${CMAKE_COMMAND}
          -S "${CMAKE_CURRENT_LIST_DIR}/resolve"
          -B "${CMAKE_CURRENT_BINARY_DIR}/resolve-build"
          -DYOLO_ORT_MODULE=${CMAKE_CURRENT_LIST_DIR}/../../cmake/yolo_ort.cmake
  RESULT_VARIABLE _resolve_result
  OUTPUT_VARIABLE _resolve_output
  ERROR_VARIABLE _resolve_output
)
if(NOT _resolve_result EQUAL 0)
  message(FATAL_ERROR "resolve/link checks failed: ${_resolve_output}")
endif()
