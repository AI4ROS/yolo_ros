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

# Location property of an imported target, trying the configurations a package
# may export (single-config packages use NOCONFIG, config-aware ones list
# IMPORTED_CONFIGURATIONS). Falls back one level through INTERFACE_LINK_LIBRARIES
# for wrapper targets that only forward to the real one.
function(_yolo_ort_target_location _out _target)
  set(_depth 1)
  if(ARGC GREATER 2)
    set(_depth ${ARGV2})
  endif()

  set(_location "")
  foreach(_property IMPORTED_LOCATION IMPORTED_LOCATION_RELEASE
                    IMPORTED_LOCATION_NOCONFIG)
    if(NOT _location)
      get_target_property(_location "${_target}" "${_property}")
    endif()
  endforeach()

  if(NOT _location)
    get_target_property(_configs "${_target}" IMPORTED_CONFIGURATIONS)
    if(_configs)
      foreach(_config IN LISTS _configs)
        if(NOT _location)
          get_target_property(_location "${_target}"
                              "IMPORTED_LOCATION_${_config}")
        endif()
      endforeach()
    endif()
  endif()

  if(NOT _location AND _depth GREATER 0)
    get_target_property(_links "${_target}" INTERFACE_LINK_LIBRARIES)
    if(_links)
      foreach(_link IN LISTS _links)
        if(NOT _location AND TARGET "${_link}")
          _yolo_ort_target_location(_location "${_link}" 0)
        endif()
      endforeach()
    endif()
  endif()

  set(${_out} "${_location}" PARENT_SCOPE)
endfunction()

# Full path of the ONNX Runtime library the package links against: the imported
# target when the vendor package found an installed ONNX Runtime (conda, system),
# otherwise <prefix>/lib/libonnxruntime.<ext> derived from the exported include
# directory (the vendored tarball / source-build layout). Empty when neither
# works, which makes every probe below report false.
function(yolo_ort_resolve_library _out)
  set(${_out} "" PARENT_SCOPE)

  if(TARGET onnxruntime::onnxruntime)
    _yolo_ort_target_location(_location onnxruntime::onnxruntime)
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

# Rewrite the vendor package's exported link list to the resolved library.
# Imported target entries are kept: they carry the include directories and link
# interface the installed (conda/system) package relies on. Plain library names
# are replaced by the resolved path.
function(yolo_ort_link_libraries _out _resolved _libraries)
  set(_result "")
  set(_kept_target FALSE)

  foreach(_lib IN LISTS _libraries)
    if(TARGET "${_lib}")
      set(_kept_target TRUE)
      list(APPEND _result "${_lib}")
    elseif(NOT _lib MATCHES "onnxruntime")
      list(APPEND _result "${_lib}")
    endif()
  endforeach()

  if(NOT _kept_target AND NOT _resolved STREQUAL "")
    list(APPEND _result "${_resolved}")
  endif()

  set(${_out} "${_result}" PARENT_SCOPE)
endfunction()
