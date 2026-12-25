# TetherModule.cmake — helper for external "Tether module" projects.
#
# Include this AFTER find_package(Tether) has located the package:
#
#   # --- bootstrap: locate the Tether package (build tree or install) ---
#   if(NOT Tether_DIR)
#       foreach(_d IN ITEMS "$ENV{TETHER_DIR}"
#                            "${CMAKE_CURRENT_SOURCE_DIR}/../Tether/build")
#           if(EXISTS "${_d}/TetherConfig.cmake")
#               set(Tether_DIR "${_d}")
#           endif()
#       endforeach()
#   endif()
#   find_package(Tether REQUIRED)          # or QUIET for optional use
#   include("${Tether_DIR}/TetherModule.cmake")
#
# Tether_DIR resolution order: -DTether_DIR= / CMake cache > $TETHER_DIR
# env > ../Tether/build (sibling checkout) > installed package found via
# CMAKE_PREFIX_PATH / default prefixes. Both layouts expose this file as
# ${Tether_DIR}/TetherModule.cmake (build tree: copied at configure time;
# install: <prefix>/lib/cmake/Tether/).
#
# Provided macros/functions (all underscore-prefixed internals):

# tether_module_setup()
#   Directory-level defaults for a Tether module:
#     - C++23, extensions off, standard required
#     - binaries -> <build>/bin, libs -> <build>/lib  (matches the
#       TetherWebUI parity-test sibling-path convention)
#     - ccache launcher when available (TETHER_MODULE_CCACHE=OFF disables)
macro(tether_module_setup)
    set(CMAKE_CXX_STANDARD 23)
    set(CMAKE_CXX_STANDARD_REQUIRED ON)
    set(CMAKE_CXX_EXTENSIONS OFF)
    if(NOT DEFINED CMAKE_RUNTIME_OUTPUT_DIRECTORY)
        set(CMAKE_RUNTIME_OUTPUT_DIRECTORY "${CMAKE_BINARY_DIR}/bin")
    endif()
    if(NOT DEFINED CMAKE_LIBRARY_OUTPUT_DIRECTORY)
        set(CMAKE_LIBRARY_OUTPUT_DIRECTORY "${CMAKE_BINARY_DIR}/lib")
    endif()
    if(NOT DEFINED CMAKE_ARCHIVE_OUTPUT_DIRECTORY)
        set(CMAKE_ARCHIVE_OUTPUT_DIRECTORY "${CMAKE_BINARY_DIR}/lib")
    endif()
    if(NOT DEFINED TETHER_MODULE_CCACHE)
        set(TETHER_MODULE_CCACHE ON)
    endif()
    if(TETHER_MODULE_CCACHE AND NOT DEFINED CMAKE_CXX_COMPILER_LAUNCHER
       AND NOT MSVC AND NOT CMAKE_CROSSCOMPILING)
        find_program(_tether_ccache NAMES ccache)
        if(_tether_ccache)
            set(CMAKE_CXX_COMPILER_LAUNCHER "${_tether_ccache}")
        endif()
        unset(_tether_ccache)
    endif()
endmacro()

# tether_pick_variant(<base> <out-var>)
#   Resolves the exported Tether target for a component, preferring the
#   shared variant when both exist (same convention as Tether's own
#   convenience aliases). Fails configure when neither exists.
function(tether_pick_variant base out_var)
    if(TARGET Tether::${base}_shared)
        set(${out_var} Tether::${base}_shared PARENT_SCOPE)
    elseif(TARGET Tether::${base}_static)
        set(${out_var} Tether::${base}_static PARENT_SCOPE)
    else()
        message(FATAL_ERROR
            "Tether::${base}_shared/_static not found — is the '${base}' "
            "component enabled in this Tether build?")
    endif()
endfunction()

# tether_pick_variants(<out-list-var> <base> [<base>...])
#   tether_pick_variant for several components at once.
function(tether_pick_variants out_var)
    set(_picked "")
    foreach(_base ${ARGN})
        tether_pick_variant(${_base} _one)
        list(APPEND _picked ${_one})
    endforeach()
    set(${out_var} "${_picked}" PARENT_SCOPE)
endfunction()

# tether_pkg_check(<prefix> <pkg-config-module> [REQUIRED])
#   Thin wrapper over pkg_check_modules(<prefix> QUIET <module>) —
#   defines <prefix>_FOUND / _LIBRARIES / _INCLUDE_DIRS / _CFLAGS like
#   pkg-config does. REQUIRED promotes a missing dep to a hard error.
function(tether_pkg_check prefix module)
    set(_req "")
    if(ARGN STREQUAL "REQUIRED")
        set(_req REQUIRED)
    endif()
    find_package(PkgConfig QUIET)
    if(PkgConfig_FOUND)
        pkg_check_modules(${prefix} ${_req} ${module})
    else()
        set(${prefix}_FOUND FALSE PARENT_SCOPE)
        set(${prefix}_LIBRARIES "" PARENT_SCOPE)
        set(${prefix}_INCLUDE_DIRS "" PARENT_SCOPE)
        if(ARGN STREQUAL "REQUIRED")
            message(FATAL_ERROR "pkg-config not found; cannot locate ${module}")
        endif()
    endif()
endfunction()

# tether_lib_dir(<out-var>)
#   Directory containing the Tether shared/static libraries for the
#   found package — handles both layouts:
#     install  <prefix>/lib/cmake/Tether  -> <prefix>/lib
#     build    <build-dir>               -> <build-dir>/lib
# Useful for BUILD_RPATH on executables linking imported Tether libs.
function(tether_lib_dir out_var)
    set(_dir "")
    foreach(_cand IN ITEMS "${Tether_DIR}/../.." "${Tether_DIR}/lib")
        file(GLOB _probe "${_cand}/libtether_*")
        if(_probe)
            set(_dir "${_cand}")
        endif()
    endforeach()
    if(_dir)
        cmake_path(NORMAL_PATH _dir)
    endif()
    set(${out_var} "${_dir}" PARENT_SCOPE)
endfunction()
