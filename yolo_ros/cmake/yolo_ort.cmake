# Copyright (c) 2026 Alejandro González Cantón
# SPDX-License-Identifier: MIT

# Probes for the execution providers whose factory is not part of OrtApi.
# ONNX Runtime exports a standalone factory symbol only when it was built with
# that provider, and a provider header alone says nothing about the library, so
# both the symbol and (where needed) the provider library are checked here.
# CUDA, TensorRT (modern) and QNN go through OrtApi / the generic
# AppendExecutionProvider call, which every build exports, so their
# availability is decided at run time by Ort::GetAvailableProviders().

if(DEFINED YOLO_ORT_CMAKE_INCLUDED)
  return()
endif()
set(YOLO_ORT_CMAKE_INCLUDED TRUE)

# Library file name of the selected ONNX Runtime.
function(_yolo_ort_library_name _out)
  if(APPLE)
    set(${_out} "libonnxruntime.dylib" PARENT_SCOPE)
  else()
    set(${_out} "libonnxruntime.so" PARENT_SCOPE)
  endif()
endfunction()

# Full path of the ONNX Runtime library the package links against: the imported
# target when the vendor package found an installed ONNX Runtime (conda, system),
# otherwise <prefix>/lib/libonnxruntime.<ext> derived from the exported include
# directory (the vendored tarball / source-build layout). Empty when neither
# works, which makes every probe below report false.
function(yolo_ort_resolve_library _out)
  set(${_out} "" PARENT_SCOPE)

  if(TARGET onnxruntime::onnxruntime)
    get_target_property(_location onnxruntime::onnxruntime IMPORTED_LOCATION)
    if(NOT _location)
      get_target_property(_location onnxruntime::onnxruntime
                          IMPORTED_LOCATION_RELEASE)
    endif()
    if(_location)
      set(${_out} "${_location}" PARENT_SCOPE)
      return()
    endif()
  endif()

  _yolo_ort_library_name(_name)
  foreach(_include IN LISTS yolo_onnxruntime_vendor_INCLUDE_DIRS)
    get_filename_component(_prefix "${_include}" DIRECTORY)
    if(EXISTS "${_prefix}/lib/${_name}")
      set(${_out} "${_prefix}/lib/${_name}" PARENT_SCOPE)
      return()
    endif()
  endforeach()
endfunction()

# Whether @p _symbol appears in the nm output @p _output.
function(yolo_ort_symbol_in_output _out _output _symbol)
  set(${_out} 0 PARENT_SCOPE)

  if(_output STREQUAL "" OR _symbol STREQUAL "")
    return()
  endif()

  string(FIND "${_output}" "${_symbol}" _position)
  if(NOT _position EQUAL -1)
    set(${_out} 1 PARENT_SCOPE)
  endif()
endfunction()

# Whether @p _library exports @p _symbol. False without nm or with an
# unreadable library, so the provider simply compiles out.
function(yolo_ort_has_symbol _out _symbol _library)
  set(${_out} 0 PARENT_SCOPE)

  if(_library STREQUAL "" OR NOT EXISTS "${_library}")
    return()
  endif()

  find_program(_yolo_ort_nm NAMES nm)
  if(NOT _yolo_ort_nm)
    return()
  endif()

  if(APPLE)
    # Mach-O: -g external symbols, -U defined-only.
    execute_process(COMMAND "${_yolo_ort_nm}" -gU "${_library}"
                    OUTPUT_VARIABLE _symbols ERROR_QUIET)
  else()
    # ELF: dynamic symbol table.
    execute_process(COMMAND "${_yolo_ort_nm}" -D "${_library}"
                    OUTPUT_VARIABLE _symbols ERROR_QUIET)
  endif()

  yolo_ort_symbol_in_output(_found "${_symbols}" "${_symbol}")
  set(${_out} ${_found} PARENT_SCOPE)
endfunction()

# Whether @p _header exists in the exported ONNX Runtime include directories.
function(yolo_ort_has_header _out _header)
  set(${_out} 0 PARENT_SCOPE)

  foreach(_include IN LISTS yolo_onnxruntime_vendor_INCLUDE_DIRS)
    if(EXISTS "${_include}/${_header}")
      set(${_out} 1 PARENT_SCOPE)
      return()
    endif()
  endforeach()
endfunction()

# Whether the provider library loaded at run time (e.g. the TensorRT provider
# .so on ONNX Runtime 1.6) sits next to @p _library.
function(yolo_ort_has_provider_library _out _ep _library)
  set(${_out} 0 PARENT_SCOPE)

  if(_library STREQUAL "" OR NOT EXISTS "${_library}")
    return()
  endif()

  get_filename_component(_lib_dir "${_library}" DIRECTORY)
  if(APPLE)
    set(_suffix "dylib")
  else()
    set(_suffix "so")
  endif()

  if(EXISTS "${_lib_dir}/libonnxruntime_providers_${_ep}.${_suffix}")
    set(${_out} 1 PARENT_SCOPE)
  endif()
endfunction()
