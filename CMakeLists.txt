# Tether Library - Modular CMakeLists.txt
# Supports both standalone CMake build and ESP-IDF component mode
#
# This builds multiple component libraries:
#   - tether_common: Shared utilities, types, configuration
#   - tether_hal: Hardware abstraction layer
#   - tether_controls: Core control algorithms (PID, LQR, LQG, Kalman, robust)
#   - tether_autotuning: Controller autotuning framework (classical + model-based)
#   - tether_gcode: G-code parsing and trajectory generation
#   - tether_export: CSV/SVG export utilities
#   - tether_motion_planner: Motion planning and replanning
#   - tether_motion_control: Real-time motion control and CiA 402 motion logic
#   - tether_identification: System identification (step/ freq/ friction/ subspace)
#   - tether_ethercat_common: Common EtherCAT types
#   - tether_ethercat_master: EtherCAT master core (protocol, mailbox, DC, FMMU, SII)
#   - tether_cia_profiles: CiA device profiles (301/401/402/404/405/406/408/410/417/430) + ETG5000
#   - tether_device_drivers: Vendor-specific device drivers (AS715N, DynaDrive, Nexcobot ESC211, Beckhoff terminals)
#   - tether_fsoe: Fail-Safe over EtherCAT (ETG 5100) safety protocol
#   - tether_ethercat_slave: EtherCAT slave emulation

# Check if we're being built as an ESP-IDF component
if(ESP_PLATFORM)
    include(${CMAKE_CURRENT_LIST_DIR}/CMakeLists_component.txt)
    return()
endif()

cmake_minimum_required(VERSION 3.16)

# Refuse in-tree configures: configure_file() writes generated headers (e.g.
# include/tether/TetherConfig.hpp) into CMAKE_CURRENT_BINARY_DIR, which for an
# in-tree build is the source tree. The stale generated copy then shadows the
# real one for other targets — and historically kept getting committed even
# though it is a build artifact. Out-of-source builds only.
if(CMAKE_CURRENT_SOURCE_DIR STREQUAL CMAKE_CURRENT_BINARY_DIR)
    message(FATAL_ERROR
        "In-tree builds are not supported.\n"
        "Please configure into a separate build directory, e.g.:\n"
        "  cmake -B build\n"
        "(If you previously configured in-tree, remove CMakeCache.txt and CMakeFiles/ first.)"
    )
endif()

include(${CMAKE_CURRENT_LIST_DIR}/cmake/TetherVersion.cmake)
project(Tether VERSION ${TETHER_VERSION} LANGUAGES C CXX)

# =============================================================================
# Compiler launcher (ccache)
# =============================================================================
# The test tree is header-heavy: a single header edit invalidates hundreds of
# translation units. Routing compilations through ccache makes those rebuilds
# near-instant when the preprocessed output is unchanged (the common case for
# doc/comment edits, rebases and mtime churn). An explicitly provided launcher
# (e.g. -DCMAKE_CXX_COMPILER_LAUNCHER=sccache) always wins.
option(TETHER_USE_CCACHE "Use ccache as the compiler launcher when available" ON)
if(TETHER_USE_CCACHE
   AND NOT CMAKE_C_COMPILER_LAUNCHER
   AND NOT CMAKE_CXX_COMPILER_LAUNCHER)
    find_program(TETHER_CCACHE_PROGRAM ccache)
    if(TETHER_CCACHE_PROGRAM)
        set(CMAKE_C_COMPILER_LAUNCHER "${TETHER_CCACHE_PROGRAM}")
        set(CMAKE_CXX_COMPILER_LAUNCHER "${TETHER_CCACHE_PROGRAM}")
        message(STATUS "Using ccache: ${TETHER_CCACHE_PROGRAM}")
    endif()
endif()

# =============================================================================
# Git Submodule Check
# =============================================================================
set(MAGIC_ENUM_PATH "${CMAKE_CURRENT_SOURCE_DIR}/dependencies/magic_enum")
if(NOT EXISTS "${MAGIC_ENUM_PATH}")
    message(FATAL_ERROR
        "Git submodule 'magic_enum' is not initialized.\n"
        "Please run the following command in the repository root:\n"
        "  git submodule update --init --recursive\n"
        "Then re-run CMake."
    )
elseif(NOT EXISTS "${MAGIC_ENUM_PATH}/include/magic_enum/magic_enum.hpp")
    message(FATAL_ERROR
        "Git submodule 'magic_enum' appears to be initialized but is empty or incomplete.\n"
        "Please run the following command in the repository root:\n"
        "  git submodule update --init --recursive\n"
        "Then re-run CMake."
    )
endif()

# Add magic_enum include directory
include_directories("${MAGIC_ENUM_PATH}/include")

set(ARGPARSE_PATH "${CMAKE_CURRENT_SOURCE_DIR}/dependencies/argparse")
if(NOT EXISTS "${ARGPARSE_PATH}")
    message(FATAL_ERROR
        "Git submodule 'argparse' is not initialized.\n"
        "Please run the following command in the repository root:\n"
        "  git submodule update --init --recursive\n"
        "Then re-run CMake."
    )
elseif(NOT EXISTS "${ARGPARSE_PATH}/include/argparse/argparse.hpp")
    message(FATAL_ERROR
        "Git submodule 'argparse' appears to be initialized but is empty or incomplete.\n"
        "Please run the following command in the repository root:\n"
        "  git submodule update --init --recursive\n"
        "Then re-run CMake."
    )
endif()

# Add argparse include directory (used by examples and tools)
include_directories("${ARGPARSE_PATH}/include")

# atomic_queue (lock-free MPMC queue for PDO mode queues)
set(ATOMIC_QUEUE_PATH "${CMAKE_CURRENT_SOURCE_DIR}/dependencies/atomic_queue")
if(NOT EXISTS "${ATOMIC_QUEUE_PATH}")
    message(FATAL_ERROR
        "Git submodule 'atomic_queue' is not initialized.\n"
        "Please run the following command in the repository root:\n"
        "  git submodule update --init --recursive\n"
        "Then re-run CMake."
    )
elseif(NOT EXISTS "${ATOMIC_QUEUE_PATH}/include/atomic_queue/atomic_queue.h")
    message(FATAL_ERROR
        "Git submodule 'atomic_queue' appears to be initialized but is empty or incomplete.\n"
        "Please run the following command in the repository root:\n"
        "  git submodule update --init --recursive\n"
        "Then re-run CMake."
    )
endif()
include_directories("${ATOMIC_QUEUE_PATH}/include")

# glaze (header-only JSON/BEVE/etc. serialization library, used by tether_klipper)
set(GLAZE_PATH "${CMAKE_CURRENT_SOURCE_DIR}/dependencies/glaze")
if(NOT EXISTS "${GLAZE_PATH}")
    message(FATAL_ERROR
        "Git submodule 'glaze' is not initialized.\n"
        "Please run the following command in the repository root:\n"
        "  git submodule update --init --recursive\n"
        "Then re-run CMake."
    )
elseif(NOT EXISTS "${GLAZE_PATH}/include/glaze/glaze.hpp")
    message(FATAL_ERROR
        "Git submodule 'glaze' appears to be initialized but is empty or incomplete.\n"
        "Please run the following command in the repository root:\n"
        "  git submodule update --init --recursive\n"
        "Then re-run CMake."
    )
endif()
include_directories("${GLAZE_PATH}/include")

# Eigen (header-only linear algebra library, used by kinematics/control/identification)
# Note: unlike other dependencies, Eigen headers live at the repo root (Eigen/Dense),
# not under an include/ subdirectory.
set(EIGEN_PATH "${CMAKE_CURRENT_SOURCE_DIR}/dependencies/eigen")
if(NOT EXISTS "${EIGEN_PATH}")
    message(FATAL_ERROR
        "Git submodule 'eigen' is not initialized.\n"
        "Please run the following command in the repository root:\n"
        "  git submodule update --init --recursive\n"
        "Then re-run CMake."
    )
elseif(NOT EXISTS "${EIGEN_PATH}/Eigen/src/Core/util/Meta.h")
    message(FATAL_ERROR
        "Git submodule 'eigen' appears to be initialized but is empty or incomplete.\n"
        "Please run the following command in the repository root:\n"
        "  git submodule update --init --recursive\n"
        "Then re-run CMake."
    )
endif()
include_directories("${EIGEN_PATH}")

# libSLIPspeed (SLIP encoder/decoder used by tether_io_protocol)
set(LIBSLIPSPEED_PATH "${CMAKE_CURRENT_SOURCE_DIR}/dependencies/libSLIPspeed")
if(NOT EXISTS "${LIBSLIPSPEED_PATH}")
    message(FATAL_ERROR
        "Git submodule 'libSLIPspeed' is not initialized.\n"
        "Please run the following command in the repository root:\n"
        "  git submodule update --init --recursive\n"
        "Then re-run CMake."
    )
elseif(NOT EXISTS "${LIBSLIPSPEED_PATH}/include/SLIPStream/Buffer.hpp")
    message(FATAL_ERROR
        "Git submodule 'libSLIPspeed' appears to be initialized but is empty or incomplete.\n"
        "Please run the following command in the repository root:\n"
        "  git submodule update --init --recursive\n"
        "Then re-run CMake."
    )
endif()

set(CMAKE_CXX_STANDARD 23)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS ON)
set(CMAKE_C_STANDARD 99)

# =============================================================================
# <format> and <print> availability check & {fmt} fallback shim
# =============================================================================
# GCC < 13 (e.g. Ubuntu 22.04's GCC 11.4) ships no <format> header at all,
# not even as <experimental/format>. GCC 13/14 has <format> but not <print>
# (added in GCC 15). When a native header is missing we fall back to the
# {fmt} submodule via a thin shim header that re-exports the fmt:: APIs
# into namespace std, so all existing `#include <format>` / `std::format(...)`
# / `#include <print>` / `std::print(...)` call sites compile unchanged.
# On toolchains that provide both real headers (GCC >= 15, recent clang/MSVC)
# the shims are not put on the include path and the standard headers are used
# directly.
#
# The <format> and <print> shims live in SEPARATE directories
# (include/tether/fmt_shim/format_shim and .../print_shim) so that each can
# be activated independently. This is critical: on GCC 13/14 (native
# <format>, no <print>) we must NOT activate the <format> shim, because
# libstdc++ internal headers (e.g. bits/chrono_io.h pulled in by <chrono>)
# do `#include <format>` and depend on libstdc++-internal symbols
# (std::__format::__write, __is_specialization_of, wformat_context, ...)
# that the {fmt} shim does not provide. Shadowing native <format> there
# breaks <chrono>. So on GCC 13/14 only the <print> shim is activated;
# native <format> is left in place. fmt::print constructs its own
# fmt::format_string from the literal, so std::print works without needing
# the <format> shim.
include(CheckIncludeFileCXX)
set(_tether_format_check_flags_backup "${CMAKE_REQUIRED_FLAGS}")
set(CMAKE_REQUIRED_FLAGS "-std=c++23")
check_include_file_cxx("format" TETHER_HAVE_NATIVE_STD_FORMAT)
check_include_file_cxx("print" TETHER_HAVE_NATIVE_STD_PRINT)
set(CMAKE_REQUIRED_FLAGS "${_tether_format_check_flags_backup}")
unset(_tether_format_check_flags_backup)

set(TETHER_FMT_SHIM_BASE "${CMAKE_CURRENT_SOURCE_DIR}/include/tether/fmt_shim")
set(TETHER_FMT_SHIM_FORMAT_DIR "${TETHER_FMT_SHIM_BASE}/format_shim")
set(TETHER_FMT_SHIM_PRINT_DIR "${TETHER_FMT_SHIM_BASE}/print_shim")

if(NOT TETHER_HAVE_NATIVE_STD_FORMAT OR NOT TETHER_HAVE_NATIVE_STD_PRINT)
    set(FMT_PATH "${CMAKE_CURRENT_SOURCE_DIR}/dependencies/fmt")
    if(NOT EXISTS "${FMT_PATH}/include/fmt/format.h")
        message(FATAL_ERROR
            "Git submodule 'fmt' is not initialized or is incomplete.\n"
            "Please run the following command in the repository root:\n"
            "  git submodule update --init --recursive\n"
            "Then re-run CMake."
        )
    endif()

    # Use {fmt} in header-only mode so no extra link step is required.
    add_compile_definitions(FMT_HEADER_ONLY)

    # {fmt} headers are needed by whichever shim(s) are active below.
    include_directories("${FMT_PATH}/include")

    # Activate each shim independently. The shim directory contains a header
    # literally named `format` or `print` so `#include <format>` / `print`
    # resolves to it. BEFORE ensures it is searched ahead of system includes.
    if(NOT TETHER_HAVE_NATIVE_STD_FORMAT)
        include_directories(BEFORE "${TETHER_FMT_SHIM_FORMAT_DIR}")
        message(STATUS "Native <format> not available; using {fmt} submodule shim as std::format polyfill.")
    else()
        message(STATUS "Native <format> available; not using {fmt} shim for <format>.")
    endif()

    if(NOT TETHER_HAVE_NATIVE_STD_PRINT)
        include_directories(BEFORE "${TETHER_FMT_SHIM_PRINT_DIR}")
        message(STATUS "Native <print> not available; using {fmt} submodule shim as std::print polyfill.")
    else()
        message(STATUS "Native <print> available; not using {fmt} shim for <print>.")
    endif()
else()
    message(STATUS "Native <format> and <print> available; not using {fmt} shim.")
endif()

# =============================================================================
# <expected> availability check & tl::expected fallback shim
# =============================================================================
# GCC < 12 (e.g. Ubuntu 22.04's GCC 11.4) ships no <expected> header at all.
# When the native header is missing we fall back to the tl::expected submodule
# via a thin shim header that re-exports tl::expected / tl::unexpected into
# namespace std, so all existing `#include <expected>` / `std::expected(...)`
# call sites compile unchanged. On toolchains that do provide a real
# <expected> (GCC >= 12, recent clang/MSVC) the shim is not put on the include
# path and the standard header is used directly.
include(CheckCXXSourceCompiles)
set(_tether_expected_check_flags_backup "${CMAKE_REQUIRED_FLAGS}")
set(CMAKE_REQUIRED_FLAGS "-std=c++23")
check_cxx_source_compiles("#include <expected>
int main() { std::expected<int,int> e = 1; return e.value(); }"
    TETHER_HAVE_NATIVE_STD_EXPECTED)
set(CMAKE_REQUIRED_FLAGS "${_tether_expected_check_flags_backup}")
unset(_tether_expected_check_flags_backup)

if(NOT TETHER_HAVE_NATIVE_STD_EXPECTED)
    message(STATUS "Native <expected> not available; using tl::expected submodule shim as std::expected polyfill.")
    set(EXPECTED_PATH "${CMAKE_CURRENT_SOURCE_DIR}/dependencies/expected")
    if(NOT EXISTS "${EXPECTED_PATH}/include/tl/expected.hpp")
        message(FATAL_ERROR
            "Git submodule 'expected' is not initialized or is incomplete.\n"
            "Please run the following command in the repository root:\n"
            "  git submodule update --init --recursive\n"
            "Then re-run CMake."
        )
    endif()

    # The shim directory contains a header literally named `expected` so that
    # `#include <expected>` resolves to it. BEFORE ensures it is searched
    # ahead of any system include path.
    include_directories(BEFORE "${CMAKE_CURRENT_SOURCE_DIR}/include/tether/expected_shim")
    include_directories("${EXPECTED_PATH}/include")
else()
    message(STATUS "Native <expected> available; not using tl::expected shim.")
endif()

# Build type defaults to Release
if(NOT CMAKE_BUILD_TYPE)
    set(CMAKE_BUILD_TYPE Release CACHE STRING "Build type" FORCE)
endif()

# Coverage support
option(TETHER_ENABLE_COVERAGE "Enable generation of coverage instrumentation and reports" OFF)
option(TETHER_BLEND_RUNTIME_CHECKS "Enable runtime blend validity checks (tangent/curvature verification)" ON)

if(TETHER_ENABLE_COVERAGE)
    if(CMAKE_CXX_COMPILER_ID MATCHES "GNU|Clang")
        message(STATUS "Coverage enabled: adding compiler flags")
        set(COVERAGE_COMPILE_FLAGS "-g -O0 --coverage")
        set(COVERAGE_LINK_FLAGS "--coverage")
        set(CMAKE_C_FLAGS "${CMAKE_C_FLAGS} ${COVERAGE_COMPILE_FLAGS}")
        set(CMAKE_CXX_FLAGS "${CMAKE_CXX_FLAGS} ${COVERAGE_COMPILE_FLAGS}")
        set(CMAKE_EXE_LINKER_FLAGS "${CMAKE_EXE_LINKER_FLAGS} ${COVERAGE_LINK_FLAGS}")
        set(CMAKE_SHARED_LINKER_FLAGS "${CMAKE_SHARED_LINKER_FLAGS} ${COVERAGE_LINK_FLAGS}")
    else()
        message(WARNING "TETHER_ENABLE_COVERAGE set but compiler doesn't appear to be GCC/Clang; coverage flags not added")
    endif()
endif()

# =============================================================================
# TETHER_COMPONENTS — FindBoost-style component selection
# =============================================================================
# When a parent project sets TETHER_COMPONENTS (e.g. "ethercat_master"),
# Tether disables all optional components and enables only the requested
# ones plus their transitive dependencies.
#
# Component dependency graph:
#   fsoe             → cia_profiles, ethercat_master, common
#   cia_profiles     → ethercat_master, common
#   drives           → ethercat_master, common
#   ethercat_master  → ethercat_common, hal, common
#   ethercat_common  → hal, common
#   motion_control   → controls, common
#   identification   → common
#   controls         → common
#   autotuning       → common
#   hal              → common
#   common           → (none)
#
# When TETHER_COMPONENTS is not defined, all TETHER_BUILD_* defaults apply
# (standalone build behavior is unchanged).

# Feature Options (defaults — overridden by TETHER_COMPONENTS if set)
option(TETHER_BUILD_COMMON "Build common utilities" ON)
option(TETHER_BUILD_HAL "Build hardware abstraction layer" ON)
option(TETHER_BUILD_PCAP "Build pcap logging utilities" ON)
option(TETHER_BUILD_CONTROLS "Build core control algorithms" ON)
option(TETHER_BUILD_AUTOTUNING "Build controller autotuning framework" ON)
option(TETHER_BUILD_GCODE "Build G-code interpreter" ON)
option(TETHER_BUILD_EXPORT "Build export utilities" ON)
option(TETHER_BUILD_MOTION_PLANNER "Build motion planner" ON)
option(TETHER_BUILD_KINEMATICS "Build kinematics models (robotics + printer kinematics)" ON)
option(TETHER_BUILD_MESH "Build adaptive scattered-data meshing and interpolation" ON)
option(TETHER_BUILD_MOTION_CONTROL "Build motion control" ON)
option(TETHER_BUILD_SERVO "Build servo testbench (Servo Magician)" ON)
option(TETHER_BUILD_IDENTIFICATION "Build system identification" ON)
option(TETHER_BUILD_ETHERCAT_COMMON "Build EtherCAT common" ON)
option(TETHER_BUILD_ETHERCAT_MASTER "Build EtherCAT master core" ON)
option(TETHER_BUILD_CIA_PROFILES "Build CiA device profiles and ETG5000" ON)
option(TETHER_ENABLE_CIA301 "Build CiA 301 common communication profile" ON)
option(TETHER_ENABLE_CIA401 "Build CiA 401 generic I/O modules" ON)
option(TETHER_ENABLE_CIA402 "Build CiA 402 drive protocol profile" ON)
option(TETHER_ENABLE_CIA404 "Build CiA 404 weighing/torque measurement" ON)
option(TETHER_ENABLE_CIA405 "Build CiA 405 IEC 61131-3 programmable" ON)
option(TETHER_ENABLE_CIA406 "Build CiA 406 encoder" ON)
option(TETHER_ENABLE_CIA408 "Build CiA 408 fluid power / valves" ON)
option(TETHER_ENABLE_CIA410 "Build CiA 410 inclinometer" ON)
option(TETHER_ENABLE_CIA417 "Build CiA 417 lift control" ON)
option(TETHER_ENABLE_CIA430 "Build CiA 430 energy metering" ON)
option(TETHER_ENABLE_ETG5000 "Build ETG5000 modular device profile" ON)
option(TETHER_BUILD_DEVICE_DRIVERS "Build vendor-specific device drivers (drives + terminals)" ON)
option(TETHER_BUILD_TERMINAL_UI "Build ncurses terminal-UI library for examples" ON)
option(TETHER_DRIVE_AS715N           "Build AS715N servo drive helper"          ON)
option(TETHER_DRIVE_DYNADRIVE        "Build DynaDrive (ANYdrive) helper"        ON)
option(TETHER_DRIVE_NEXCOBOT_ESC211  "Build Nexcobot ESC211 helper"             ON)
option(TETHER_DRIVE_RP20             "Build Kinco RP20 I/O module helper"       ON)
option(TETHER_DRIVER_BECKHOFF         "Build Beckhoff terminal drivers (EL200x, EL1xxx)" ON)
option(TETHER_DRIVE_PBLR81FGF        "Build PBLR81FGF drive helper"             ON)
option(TETHER_DRIVE_SYNAPTICON       "Build Synapticon SOMANET drive helper"    ON)
option(TETHER_BUILD_MODBUS "Build Modbus master/slave protocol stack" ON)
option(TETHER_BUILD_AUTOMATION "Build reusable automation protocol/infrastructure stack" ON)
# À-la-carte robust-strategy + protocol feature flags for tether_modbus
# (independent; see include/tether/modbus/robust/Strategy.hpp). Each flag
# compiles its strategy in/out; disabled strategies fail loudly.
option(TETHER_MODBUS_ASCII                  "Modbus ASCII serial mode" OFF)
option(TETHER_MODBUS_UDP                    "Modbus UDP transport" OFF)
option(TETHER_MODBUS_ROBUST_READ_TWICE      "Read twice / reread strategies" ON)
option(TETHER_MODBUS_ROBUST_THRICE_VOTE     "Read thrice majority vote" ON)
option(TETHER_MODBUS_ROBUST_QUORUM          "N-of-M quorum read" ON)
option(TETHER_MODBUS_ROBUST_MEDIAN          "Median read" ON)
option(TETHER_MODBUS_ROBUST_UNTIL_STABLE    "Read-until-stable" ON)
option(TETHER_MODBUS_ROBUST_STICKY          "Sticky (last-good) read" ON)
option(TETHER_MODBUS_ROBUST_WRITE_CONFIRM   "Write-and-confirm" ON)
option(TETHER_MODBUS_ROBUST_WRITE_THRICE_CONFIRM "Write thrice + confirm" ON)
option(TETHER_MODBUS_ROBUST_WRITE_WATCHDOG  "Write watchdog confirm" ON)
option(TETHER_MODBUS_ROBUST_BCAST_FOLLOWUP  "Broadcast write + follow-up verify" ON)
option(TETHER_MODBUS_ROBUST_STATS           "Assurance statistics counters" ON)
option(TETHER_MODBUS_IO_BRIDGE "Expose Modbus registers via tether::io (needs IO_PROTOCOL)" ON)
option(TETHER_MODBUS_ESP_UART  "ESP-IDF UART link backend (ESP32 only)" OFF)
option(TETHER_BUILD_FSOE "Build Fail-Safe over EtherCAT (FSoE)" ON)
option(TETHER_BUILD_ETHERCAT_SLAVE "Build EtherCAT slave emulation" ON)
option(TETHER_BUILD_SIMULATION "Build simulation systems" ON)
option(TETHER_BUILD_DESTABILIZER "Build destabilizer adversarial testing" ON)
option(TETHER_BUILD_IO_PROTOCOL "Build IO protocol (SLIP-based parameter streaming)" ON)
# IO protocol compile-time capability flags (see include/tether/io/IoConfig.hpp)
option(TETHER_IO_ENABLE_SCHEMA "IO: schema negotiation/catalog/digest machinery" ON)
option(TETHER_IO_ENABLE_DYNAMIC_SCHEMA "IO: variable-layout schema kinds (strings, maps, oneofs)" ON)
option(TETHER_IO_ENABLE_STREAMING "IO: ConfigureStream/Start/Stop/StreamData" ON)
option(TETHER_IO_ENABLE_STREAM_FILTERS "IO: schema-typed stream filters" ON)
option(TETHER_IO_ENABLE_THRESHOLDS "IO: per-entry stream change thresholds" ON)
option(TETHER_IO_ENABLE_SNAPSHOTS "IO: atomic snapshot reads" ON)
option(TETHER_IO_ENABLE_FUNCTIONS "IO: function registry + CallFunction/InvokeEx/peer calls" ON)
option(TETHER_IO_ENABLE_INPUT_STREAMS "IO: client-to-server input streams" ON)
option(TETHER_IO_ENABLE_DATALOG "IO: binary datalogging" ON)
option(TETHER_IO_ENABLE_LOG_SUBSCRIPTIONS "IO: server-side log subscriptions" ON)
option(TETHER_IO_ENABLE_METADATA "IO: entry metadata + GetMetadata" ON)
option(TETHER_IO_ENABLE_CATALOG_NOTIFY "IO: CatalogChanged push notifications" ON)
option(TETHER_IO_ENABLE_SERVER "IO: Session/Server role" ON)
option(TETHER_IO_ENABLE_CLIENT "IO: TetherIOClient role" ON)
option(TETHER_IO_TRANSPORT_TCP "IO: POSIX TCP transport" ON)
option(TETHER_IO_TRANSPORT_SERIAL "IO: serial transport" ON)
option(TETHER_IO_TRANSPORT_WS "IO: WebSocket transport" ON)
# IO sizing knobs; empty = header default from IoConfig.hpp
set(TETHER_IO_MAX_MESSAGE_SIZE "" CACHE STRING "IO: max decoded message bytes")
set(TETHER_IO_MAX_STREAM_ENTRIES "" CACHE STRING "IO: max entries per ConfigureStream")
set(TETHER_IO_MAX_PENDING_INVOKES "" CACHE STRING "IO: max outstanding InvokeEx calls")
set(TETHER_IO_MAX_LOG_SUBSCRIPTIONS "" CACHE STRING "IO: max log subscriptions per session")
option(TETHER_BUILD_KLIPPER "Build Klipper protocol implementation" ON)
option(TETHER_ENABLE_KLIPPER_CAN "Enable Klipper CAN transport (requires SocketCAN)" OFF)
option(TETHER_ENABLE_PRESSURE_ADVANCE "Enable pressure advance for extruders (compile-time; runtime opt-in)" ON)
option(TETHER_ENABLE_SII "Enable EtherCAT SII EEPROM support (CachedSIIReader, SIIManager)" ON)

# Glaze-based JSON I/O for the Klipper data dictionary.  This is auto-detected
# below; if Glaze cannot be compiled with the active C++23 toolchain it is
# forced OFF, which in turn disables the optional Klipper HTTP server.
option(TETHER_ENABLE_KLIPPER_JSON "Enable Glaze-based JSON I/O for tether_klipper (requires a C++23 capable Glaze)" ON)

# Auto-detect usable Glaze support.  GCC 11 and other older toolchains cannot
# compile glaze/glaze.hpp, so the JSON layer is disabled gracefully.
include(CheckCXXSourceCompiles)
set(_tether_glaze_check_flags_backup "${CMAKE_REQUIRED_FLAGS}")
set(_tether_glaze_check_includes_backup "${CMAKE_REQUIRED_INCLUDES}")
set(CMAKE_REQUIRED_FLAGS "-std=c++23")
set(CMAKE_REQUIRED_INCLUDES "${GLAZE_PATH}/include")
check_cxx_source_compiles("
#include <glaze/glaze.hpp>
int main() {
    glz::generic g;
    g[\"key\"] = 1.0;
    auto s = glz::write_json(g);
    auto r = glz::read_json<glz::generic>(\"{}\");
    (void)s;
    (void)r;
    return 0;
}
" TETHER_KLIPPER_HAS_GLAZE)
set(CMAKE_REQUIRED_FLAGS "${_tether_glaze_check_flags_backup}")
set(CMAKE_REQUIRED_INCLUDES "${_tether_glaze_check_includes_backup}")
unset(_tether_glaze_check_flags_backup)
unset(_tether_glaze_check_includes_backup)

if(NOT TETHER_KLIPPER_HAS_GLAZE)
    message(STATUS "Glaze not usable with this toolchain; disabling Klipper JSON and HTTP layers.")
    set(TETHER_ENABLE_KLIPPER_JSON OFF CACHE BOOL "Enable Glaze-based JSON I/O for tether_klipper" FORCE)
    set(TETHER_ENABLE_KLIPPER_HTTP OFF CACHE BOOL "Build native HTTP/WebSocket server for Mainsail/Fluidd" FORCE)
else()
    # Glaze compiles with this toolchain: also enable JSON-based server-side
    # application-profile document validation (tether/io/ApplicationProfile.hpp).
    add_compile_definitions(TETHER_IO_HAS_GLAZE=1)
endif()

# Native HTTP/WebSocket server for Mainsail/Fluidd (requires Drogon).
# Default: ON only if both Drogon and jsoncpp are found on the system.
# Hard error if user forces ON but Drogon is unavailable.
# Note: Drogon depends on jsoncpp. We do NOT vendor/fetch jsoncpp — if it
# isn't installed system-wide, the Drogon-dependent features (klipper HTTP
# server, Drogon-based examples) are simply disabled. Install jsoncpp-dev
# (and libdrogon-dev) to enable them.
find_package(Jsoncpp QUIET)
if(NOT Jsoncpp_FOUND)
    # Try pkg-config or manual detection as a fallback
    find_path(JSONCPP_INCLUDE_DIRS NAMES json/json.h PATH_SUFFIXES jsoncpp)
    find_library(JSONCPP_LIBRARIES NAMES jsoncpp)
    if(JSONCPP_INCLUDE_DIRS AND JSONCPP_LIBRARIES)
        set(Jsoncpp_FOUND TRUE)
    endif()
endif()

# Only attempt Drogon detection if jsoncpp is available — Drogon's CMake
# config calls find_dependency(Jsoncpp) and will hard-fail otherwise.
if(Jsoncpp_FOUND)
    # Provide stub find modules for Drogon's optional DB dependencies (pg,
    # SQLite3, MySQL) that may not be installed. The Debian Drogon package
    # was built with these enabled, so its CMake config requires them.
    # Tether's HTTP server does not use any database — these stubs satisfy
    # find_dependency() so the config completes. They provide empty
    # INTERFACE targets with no actual linkage.
    list(APPEND CMAKE_MODULE_PATH "${CMAKE_CURRENT_SOURCE_DIR}/cmake/drogon_compat")

    find_package(Drogon QUIET)
endif()
if(Drogon_FOUND)
    set(TETHER_ENABLE_KLIPPER_HTTP_DEFAULT ON)
else()
    set(TETHER_ENABLE_KLIPPER_HTTP_DEFAULT OFF)
endif()
option(TETHER_ENABLE_KLIPPER_HTTP "Build native HTTP/WebSocket server for Mainsail/Fluidd (requires Drogon)"
       ${TETHER_ENABLE_KLIPPER_HTTP_DEFAULT})
option(TETHER_BUILD_TESTS "Build tests" ON)
option(TETHER_BUILD_EXAMPLES "Build examples" ON)
option(TETHER_BUILD_BENCHMARKS "Build benchmarks" OFF)

# Optional small tools (non-library utilities)
# Enabled by default: handy standalone utility to extract human-readable data from ESI XML
option(TETHER_BUILD_EXTRACT_ESI "Build extract_esi_xml utility" ON)
option(TETHER_BUILD_IO_CLIENT "Build tether_io_client CLI utility" ON)

option(TETHER_BUILD_PYTHON_BINDINGS "Build Python bindings" ON)
option(TETHER_BUILD_SHARED_LIBS "Build Tether component libraries as shared" ON)
option(TETHER_BUILD_STATIC_LIBS "Build Tether component libraries as static" OFF)

# EtherCAT-over-UDP encapsulation (default: OFF for zero overhead).
# When enabled, the master can wrap EtherCAT frames in Ethernet/IPv4/UDP.
option(TETHER_ENABLE_UDP_ENCAPSULATION "Enable EtherCAT-over-UDP encapsulation support" OFF)

# Conditional debug gating framework (default: ON).
# When disabled, all DebugGate code compiles to no-ops with zero overhead.
option(TETHER_DEBUG_GATE_ENABLED "Enable conditional debug gating framework" ON)

# --- Apply TETHER_COMPONENTS selection ---
if(DEFINED TETHER_COMPONENTS)
    # Transitive dependency map: component → list of dependencies
    set(_tether_component_deps_common          "")
    set(_tether_component_deps_hal             "common")
    set(_tether_component_deps_controls        "common")
    set(_tether_component_deps_autotuning      "common")
    set(_tether_component_deps_kinematics       "common")
    set(_tether_component_deps_mesh             "common")
    set(_tether_component_deps_motion_control  "controls;common")
    set(_tether_component_deps_identification  "common")
    set(_tether_component_deps_ethercat_common "hal;common")
    set(_tether_component_deps_ethercat_master "ethercat_common;hal;common")
    set(_tether_component_deps_cia_profiles    "ethercat_master;common")
    set(_tether_component_deps_device_drivers  "ethercat_master;common")
    set(_tether_component_deps_terminal_ui     "common")
    set(_tether_component_deps_fsoe            "cia_profiles;ethercat_master;common")
    set(_tether_component_deps_ethercat_slave  "ethercat_common;hal;common")
    set(_tether_component_deps_pcap            "common")
    set(_tether_component_deps_gcode           "common")
    set(_tether_component_deps_export          "common")
    set(_tether_component_deps_motion_planner  "common")
    set(_tether_component_deps_simulation      "common")
    set(_tether_component_deps_io_protocol     "automation;common")
    set(_tether_component_deps_automation      "common")
    set(_tether_component_deps_destabilizer    "simulation;common")
    set(_tether_component_deps_klipper         "kinematics;motion_planner;gcode;export;common")

    # All valid component names
    set(_tether_all_components
        common hal pcap controls autotuning gcode export motion_planner
        kinematics mesh motion_control identification ethercat_common
        ethercat_master cia_profiles device_drivers fsoe ethercat_slave
        simulation destabilizer automation io_protocol terminal_ui klipper)

    # Resolve transitive closure of requested components
    set(_tether_enabled ${TETHER_COMPONENTS})
    set(_tether_queue ${TETHER_COMPONENTS})
    while(_tether_queue)
        list(POP_FRONT _tether_queue _comp)
        # Validate component name
        if(NOT _comp IN_LIST _tether_all_components)
            message(FATAL_ERROR "TETHER_COMPONENTS: unknown component '${_comp}'. "
                "Valid components: ${_tether_all_components}")
        endif()
        # Add dependencies not already in the enabled set
        foreach(_dep ${_tether_component_deps_${_comp}})
            if(NOT _dep IN_LIST _tether_enabled)
                list(APPEND _tether_enabled ${_dep})
                list(APPEND _tether_queue ${_dep})
            endif()
        endforeach()
    endwhile()

    # Disable everything first
    set(_tether_build_vars
        COMMON HAL PCAP CONTROLS AUTOTUNING GCODE EXPORT MOTION_PLANNER
        KINEMATICS MESH MOTION_CONTROL IDENTIFICATION ETHERCAT_COMMON
        ETHERCAT_MASTER CIA_PROFILES DEVICE_DRIVERS FSOE ETHERCAT_SLAVE
        SIMULATION DESTABILIZER AUTOMATION IO_PROTOCOL TERMINAL_UI KLIPPER)
    foreach(_var ${_tether_build_vars})
        set(TETHER_BUILD_${_var} OFF CACHE BOOL "" FORCE)
    endforeach()

    # Enable only the resolved components
    foreach(_comp ${_tether_enabled})
        string(TOUPPER ${_comp} _comp_upper)
        set(TETHER_BUILD_${_comp_upper} ON CACHE BOOL "" FORCE)
    endforeach()

    # Disable non-library targets when used as a subproject
    set(TETHER_BUILD_TESTS OFF CACHE BOOL "" FORCE)
    set(TETHER_BUILD_EXAMPLES OFF CACHE BOOL "" FORCE)
    set(TETHER_BUILD_BENCHMARKS OFF CACHE BOOL "" FORCE)
    set(TETHER_BUILD_EXTRACT_ESI OFF CACHE BOOL "" FORCE)
    set(TETHER_BUILD_PYTHON_BINDINGS OFF CACHE BOOL "" FORCE)

    # Disable Klipper-dependent feature toggles unless klipper was
    # explicitly requested.  These default ON (or ON-when-Drogon-found)
    # but are meaningless without the klipper component and would trip
    # the validation checks below.
    if(NOT klipper IN_LIST _tether_enabled)
        set(TETHER_BUILD_KLIPPER OFF CACHE BOOL "" FORCE)
        set(TETHER_ENABLE_KLIPPER_HTTP OFF CACHE BOOL "" FORCE)
        set(TETHER_ENABLE_KLIPPER_CAN OFF CACHE BOOL "" FORCE)
        set(TETHER_ENABLE_PRESSURE_ADVANCE OFF CACHE BOOL "" FORCE)
    endif()

    message(STATUS "Tether: TETHER_COMPONENTS=${TETHER_COMPONENTS}")
    message(STATUS "Tether: resolved components (with deps): ${_tether_enabled}")
endif()

if(NOT TETHER_BUILD_SHARED_LIBS AND NOT TETHER_BUILD_STATIC_LIBS)
    message(FATAL_ERROR "At least one of TETHER_BUILD_SHARED_LIBS or TETHER_BUILD_STATIC_LIBS must be ON")
endif()

if(WIN32)
    set(CMAKE_WINDOWS_EXPORT_ALL_SYMBOLS ON)
endif()

# Platform detection
if(CMAKE_SYSTEM_NAME STREQUAL "Linux")
    set(TETHER_PLATFORM_LINUX ON)
elseif(CMAKE_SYSTEM_NAME STREQUAL "Windows")
    set(TETHER_PLATFORM_WINDOWS ON)
elseif(CMAKE_SYSTEM_NAME STREQUAL "Darwin")
    set(TETHER_PLATFORM_MACOS ON)
endif()

# Set root directory for component cmake files
set(TETHER_ROOT ${CMAKE_CURRENT_SOURCE_DIR})

# Place all executables in a single `bin` directory at the top-level build dir (no subdirectories)
# and place libraries/archives in `lib` next to it. This enforces a flat layout for tools and
# examples so their binaries are all found in ${CMAKE_BINARY_DIR}/bin.
set(TETHER_BIN_DIR "${CMAKE_BINARY_DIR}/bin")

# Single-config generators
if(NOT CMAKE_CONFIGURATION_TYPES)
    set(CMAKE_RUNTIME_OUTPUT_DIRECTORY ${TETHER_BIN_DIR})
    set(CMAKE_LIBRARY_OUTPUT_DIRECTORY "${CMAKE_BINARY_DIR}/lib")
    set(CMAKE_ARCHIVE_OUTPUT_DIRECTORY "${CMAKE_BINARY_DIR}/lib")
else()
    # Multi-config generators (Visual Studio, Xcode) require per-configuration variables
    foreach(cfg ${CMAKE_CONFIGURATION_TYPES})
        string(TOUPPER ${cfg} CFG)
        set(CMAKE_RUNTIME_OUTPUT_DIRECTORY_${CFG} ${TETHER_BIN_DIR})
        set(CMAKE_LIBRARY_OUTPUT_DIRECTORY_${CFG} "${CMAKE_BINARY_DIR}/lib")
        set(CMAKE_ARCHIVE_OUTPUT_DIRECTORY_${CFG} "${CMAKE_BINARY_DIR}/lib")
    endforeach()
endif()

# =============================================================================
# Generated config header (tether/TetherConfig.hpp)
# =============================================================================
# TetherConfig.hpp.in exposes TETHER_ENABLE_* macros, but the component
# options above are named TETHER_BUILD_* for historical reasons. Map the
# BUILD_* options onto the ENABLE_* names so the generated header reflects
# what is actually being built. Options that already use the ENABLE_* name
# (TETHER_ENABLE_CIA*, TETHER_ENABLE_SII, TETHER_ENABLE_KLIPPER_CAN/HTTP,
# TETHER_ENABLE_PRESSURE_ADVANCE) are read by configure_file() directly.
set(TETHER_ENABLE_ETHERCAT   ${TETHER_BUILD_ETHERCAT_MASTER})
set(TETHER_ENABLE_GCODE      ${TETHER_BUILD_GCODE})
set(TETHER_ENABLE_MOTION     ${TETHER_BUILD_MOTION_CONTROL})
set(TETHER_ENABLE_CONTROL    ${TETHER_BUILD_CONTROLS})
set(TETHER_ENABLE_FSOE       ${TETHER_BUILD_FSOE})
set(TETHER_ENABLE_HAL        ${TETHER_BUILD_HAL})
set(TETHER_ENABLE_KINEMATICS ${TETHER_BUILD_KINEMATICS})
set(TETHER_ENABLE_KLIPPER    ${TETHER_BUILD_KLIPPER})
# HAL backends: ESP32 builds never reach this file (ESP_PLATFORM returns
# early); there is no STM32 HAL yet.
set(TETHER_ENABLE_ESP32_HAL  OFF)
set(TETHER_ENABLE_STM32_HAL  OFF)
set(TETHER_ENABLE_LINUX_HAL  ${TETHER_PLATFORM_LINUX})

# Generate config header
configure_file(
    ${CMAKE_CURRENT_SOURCE_DIR}/include/tether/TetherConfig.hpp.in
    ${CMAKE_CURRENT_BINARY_DIR}/include/tether/TetherConfig.hpp
)

# The generated header must win over any stale copy in the source tree for
# EVERY target in this directory and below (components, tests, examples).
# Directory-scope BEFORE applies to all targets created after this point,
# unlike the per-target include dirs in cmake/components/*.cmake which are
# inconsistent. CMAKE_CURRENT_BINARY_DIR (not CMAKE_BINARY_DIR) resolves to
# the correct directory when Tether is used via add_subdirectory().
include_directories(BEFORE "${CMAKE_CURRENT_BINARY_DIR}/include")

# =============================================================================
# Include Component CMake Files
# =============================================================================

# Common (always built - foundation for everything)
if(TETHER_BUILD_COMMON)
    include(${CMAKE_CURRENT_SOURCE_DIR}/cmake/components/common.cmake)
endif()

# PcapNG logging
if(TETHER_BUILD_PCAP)
    include(${CMAKE_CURRENT_SOURCE_DIR}/cmake/components/pcap.cmake)
endif()

# HAL
if(TETHER_BUILD_HAL)
    include(${CMAKE_CURRENT_SOURCE_DIR}/cmake/components/hal.cmake)
endif()

# Controls (core controllers)
if(TETHER_BUILD_CONTROLS)
    include(${CMAKE_CURRENT_SOURCE_DIR}/cmake/components/controls.cmake)
endif()

# Autotuning (depends on common; fully self-contained)
if(TETHER_BUILD_AUTOTUNING)
    include(${CMAKE_CURRENT_SOURCE_DIR}/cmake/components/autotuning.cmake)
endif()

# GCode
if(TETHER_BUILD_GCODE)
    include(${CMAKE_CURRENT_SOURCE_DIR}/cmake/components/gcode.cmake)
endif()

# Motion Geometry (lightweight core; no dependency on export or blend)
if(TETHER_BUILD_MOTION_PLANNER)
    include(${CMAKE_CURRENT_SOURCE_DIR}/cmake/components/motion_geometry.cmake)
endif()

# Export
if(TETHER_BUILD_EXPORT)
    include(${CMAKE_CURRENT_SOURCE_DIR}/cmake/components/export.cmake)
endif()

# Motion Planner
if(TETHER_BUILD_MOTION_PLANNER)
    include(${CMAKE_CURRENT_SOURCE_DIR}/cmake/components/motion_planner.cmake)
endif()

# Identification (depends on common; fully self-contained)
if(TETHER_BUILD_IDENTIFICATION)
    include(${CMAKE_CURRENT_SOURCE_DIR}/cmake/components/identification.cmake)
endif()

# Kinematics (header-only; depends on common)
if(TETHER_BUILD_KINEMATICS)
    include(${CMAKE_CURRENT_SOURCE_DIR}/cmake/components/kinematics.cmake)
endif()

# Mesh (header-only adaptive meshing/interpolation; depends on common)
if(TETHER_BUILD_MESH)
    include(${CMAKE_CURRENT_SOURCE_DIR}/cmake/components/mesh.cmake)
endif()

# Motion Control
if(TETHER_BUILD_MOTION_CONTROL)
    include(${CMAKE_CURRENT_SOURCE_DIR}/cmake/components/motion_control.cmake)
endif()

# EtherCAT Common
if(TETHER_BUILD_ETHERCAT_COMMON)
    include(${CMAKE_CURRENT_SOURCE_DIR}/cmake/components/ethercat_common.cmake)
endif()

# ESI XML parser (separate from ethercat_common to keep tinyxml2 out of the
# runtime shared library; only needed by tools/tests/examples that parse ESI files)
if(TETHER_BUILD_EXTRACT_ESI)
    include(${CMAKE_CURRENT_SOURCE_DIR}/cmake/components/esi.cmake)
endif()

# If we are building the EtherCAT master, enable the feature macro so
# host-only stubs and conditional tests are excluded automatically.
if(TETHER_BUILD_ETHERCAT_MASTER)
    add_compile_definitions(TETHER_ENABLE_ETHERCAT=1)
endif()

# If we are building the Klipper component, enable the feature macro.
if(TETHER_BUILD_KLIPPER)
    add_compile_definitions(TETHER_ENABLE_KLIPPER=1)
endif()

# Validate and enable the Klipper HTTP server feature.
if(TETHER_ENABLE_KLIPPER_HTTP)
    if(NOT Drogon_FOUND)
        message(FATAL_ERROR
            "TETHER_ENABLE_KLIPPER_HTTP=ON but Drogon was not found.\n"
            "Install Drogon (e.g. 'apt install libdrogon-dev', 'vcpkg install drogon', "
            "or build from https://github.com/drogonframework/drogon) "
            "or set -DTETHER_ENABLE_KLIPPER_HTTP=OFF.")
    endif()
    if(NOT TETHER_BUILD_KLIPPER)
        message(FATAL_ERROR "TETHER_ENABLE_KLIPPER_HTTP requires TETHER_BUILD_KLIPPER=ON.")
    endif()
    if(NOT TETHER_ENABLE_KLIPPER_JSON)
        message(FATAL_ERROR "TETHER_ENABLE_KLIPPER_HTTP requires TETHER_ENABLE_KLIPPER_JSON=ON.")
    endif()
    add_compile_definitions(TETHER_ENABLE_KLIPPER_HTTP=1)
endif()

# Validate and enable the pressure advance feature.
if(TETHER_ENABLE_PRESSURE_ADVANCE)
    if(NOT TETHER_BUILD_KLIPPER)
        message(FATAL_ERROR "TETHER_ENABLE_PRESSURE_ADVANCE requires TETHER_BUILD_KLIPPER=ON.")
    endif()
    add_compile_definitions(TETHER_ENABLE_PRESSURE_ADVANCE=1)
endif()

# Propagate blend runtime checks option to all targets
if(TETHER_BLEND_RUNTIME_CHECKS)
    add_compile_definitions(TETHER_BLEND_RUNTIME_CHECKS=1)
else()
    add_compile_definitions(TETHER_BLEND_RUNTIME_CHECKS=0)
endif()

# SDO diagnostic tracing
if(TETHER_DIAG_SDO_IO)
    add_compile_definitions(TETHER_DIAG_SDO_IO=1)
endif()

# EtherCAT-over-UDP encapsulation
if(TETHER_ENABLE_UDP_ENCAPSULATION)
    add_compile_definitions(TETHER_ENABLE_UDP_ENCAPSULATION=1)
else()
    add_compile_definitions(TETHER_ENABLE_UDP_ENCAPSULATION=0)
endif()

# Conditional debug gating framework
if(TETHER_DEBUG_GATE_ENABLED)
    add_compile_definitions(TETHER_DEBUG_GATE_ENABLED=1)
else()
    add_compile_definitions(TETHER_DEBUG_GATE_ENABLED=0)
endif()

# EtherCAT Master (core: protocol, mailbox, raw, FMMU, SII, reset)
if(TETHER_BUILD_ETHERCAT_MASTER)
    include(${CMAKE_CURRENT_SOURCE_DIR}/cmake/components/ethercat_master.cmake)
endif()

# CiA device profiles + ETG5000 (depends on ethercat_master and common)
if(TETHER_BUILD_CIA_PROFILES AND TETHER_BUILD_ETHERCAT_MASTER)
    include(${CMAKE_CURRENT_SOURCE_DIR}/cmake/components/cia_profiles.cmake)
endif()

# Vendor-specific device drivers — drives + terminals (depends on ethercat_master)
if(TETHER_BUILD_DEVICE_DRIVERS AND TETHER_BUILD_ETHERCAT_MASTER)
    include(${CMAKE_CURRENT_SOURCE_DIR}/cmake/components/device_drivers.cmake)
endif()

# Terminal-UI library for interactive examples (needs ncurses; self-disables)
if(TETHER_BUILD_TERMINAL_UI)
    include(${CMAKE_CURRENT_SOURCE_DIR}/cmake/components/terminal_ui.cmake)
endif()

# FSoE — Fail-Safe over EtherCAT (depends on ethercat_master and cia_profiles)
if(TETHER_BUILD_FSOE AND TETHER_BUILD_ETHERCAT_MASTER AND TETHER_BUILD_CIA_PROFILES)
    include(${CMAKE_CURRENT_SOURCE_DIR}/cmake/components/fsoe.cmake)
    # Propagate TETHER_ENABLE_FSOE to all targets so non-FSoE components
    # (e.g. ethercat_common/DebugFlags) can conditionally compile FSoE
    # debug-flag support.
    add_compile_definitions(TETHER_ENABLE_FSOE=1)
endif()

# EtherCAT Slave
if(TETHER_BUILD_ETHERCAT_SLAVE)
    include(${CMAKE_CURRENT_SOURCE_DIR}/cmake/components/ethercat_slave.cmake)
endif()

# Simulation
if(TETHER_BUILD_SIMULATION)
    include(${CMAKE_CURRENT_SOURCE_DIR}/cmake/components/simulation.cmake)
endif()

# Destabilizer (requires simulation)
if(TETHER_BUILD_DESTABILIZER AND TETHER_BUILD_SIMULATION)
    include(${CMAKE_CURRENT_SOURCE_DIR}/cmake/components/destabilizer.cmake)
endif()

# Reusable automation protocol/infrastructure stack
if(TETHER_BUILD_AUTOMATION)
    include(${CMAKE_CURRENT_SOURCE_DIR}/cmake/components/automation.cmake)
endif()

# IO Protocol (SLIP-based parameter/signal streaming)
if(TETHER_BUILD_IO_PROTOCOL)
    include(${CMAKE_CURRENT_SOURCE_DIR}/cmake/components/io_protocol.cmake)
endif()

# Servo testbench (Servo Magician): executor, rigs, run persistence, and the
# machine.servo.* IO surface. Requires motion_planner (LiveTune trajectories)
# + motion_control; the IO surface additionally links io_protocol when built.
if(TETHER_BUILD_SERVO AND TETHER_BUILD_MOTION_PLANNER AND TETHER_BUILD_MOTION_CONTROL)
    include(${CMAKE_CURRENT_SOURCE_DIR}/cmake/components/servo.cmake)
endif()

# G-code / motion path analysis components (always built)
include(${CMAKE_CURRENT_SOURCE_DIR}/cmake/components/analysis.cmake)

# Klipper protocol implementation (clean-slate, Tether motion kernel)
if(TETHER_BUILD_KLIPPER)
    include(${CMAKE_CURRENT_SOURCE_DIR}/cmake/components/klipper.cmake)
endif()

# Klipper native HTTP/WebSocket server (optional, requires Drogon)
if(TETHER_BUILD_KLIPPER AND TETHER_ENABLE_KLIPPER_HTTP)
    include(${CMAKE_CURRENT_SOURCE_DIR}/cmake/components/klipper_http.cmake)
endif()

# Modbus master/slave protocol stack
if(TETHER_BUILD_MODBUS)
    include(${CMAKE_CURRENT_SOURCE_DIR}/cmake/components/modbus.cmake)
endif()

# =============================================================================
# Create Combined "tether" Library (for backward compatibility)
# =============================================================================
# TETHER_ALL_TARGETS collects the real (non-alias) library targets for installation.
set(TETHER_ALL_TARGETS "")

# Helper to collect real targets from component variables
macro(tether_collect_targets var_prefix)
    if(DEFINED ${var_prefix}_TARGETS)
        foreach(_tgt ${${var_prefix}_TARGETS})
            if(TARGET ${_tgt})
                list(APPEND TETHER_ALL_TARGETS ${_tgt})
            endif()
        endforeach()
    endif()
endmacro()

tether_collect_targets(TETHER_COMMON)
tether_collect_targets(TETHER_PCAP)
tether_collect_targets(TETHER_HAL)
tether_collect_targets(TETHER_CONTROLS)
tether_collect_targets(TETHER_AUTOTUNING)
tether_collect_targets(TETHER_GCODE)
tether_collect_targets(TETHER_EXPORT)
tether_collect_targets(TETHER_MOTION_GEOMETRY)
tether_collect_targets(TETHER_MOTION_PLANNER)
tether_collect_targets(TETHER_KINEMATICS)
tether_collect_targets(TETHER_MESH)
tether_collect_targets(TETHER_MOTION_CONTROL)
tether_collect_targets(TETHER_IDENTIFICATION)
tether_collect_targets(TETHER_ETHERCAT_COMMON)
tether_collect_targets(TETHER_ETHERCAT_MASTER)
tether_collect_targets(TETHER_CIA_PROFILES)
tether_collect_targets(TETHER_DEVICE_DRIVERS)
tether_collect_targets(TETHER_TERMINAL_UI)
tether_collect_targets(TETHER_FSOE)
tether_collect_targets(TETHER_ETHERCAT_SLAVE)
tether_collect_targets(TETHER_SIMULATION)
tether_collect_targets(TETHER_DESTABILIZER)
tether_collect_targets(TETHER_IO_PROTOCOL)
tether_collect_targets(TETHER_AUTOMATION)
tether_collect_targets(TETHER_ANALYSIS)
tether_collect_targets(TETHER_KLIPPER)
tether_collect_targets(TETHER_KLIPPER_HTTP)
tether_collect_targets(TETHER_SLIPSPEED)

# Aliases for consumer linking (shared preferred, then static)
set(TETHER_ALL_COMPONENTS "")
if(TARGET tether_common)
    list(APPEND TETHER_ALL_COMPONENTS tether_common)
endif()
if(TARGET tether_hal)
    list(APPEND TETHER_ALL_COMPONENTS tether_hal)
endif()
if(TARGET tether_controls)
    list(APPEND TETHER_ALL_COMPONENTS tether_controls)
endif()
if(TARGET tether_autotuning)
    list(APPEND TETHER_ALL_COMPONENTS tether_autotuning)
endif()
if(TARGET tether_gcode)
    list(APPEND TETHER_ALL_COMPONENTS tether_gcode)
endif()
if(TARGET tether_export)
    list(APPEND TETHER_ALL_COMPONENTS tether_export)
endif()
if(TARGET tether_motion_planner)
    list(APPEND TETHER_ALL_COMPONENTS tether_motion_planner)
endif()
if(TARGET tether_kinematics)
    list(APPEND TETHER_ALL_COMPONENTS tether_kinematics)
endif()
if(TARGET tether_mesh)
    list(APPEND TETHER_ALL_COMPONENTS tether_mesh)
endif()
if(TARGET tether_motion_control)
    list(APPEND TETHER_ALL_COMPONENTS tether_motion_control)
endif()
if(TARGET tether_identification)
    list(APPEND TETHER_ALL_COMPONENTS tether_identification)
endif()
if(TARGET tether_ethercat_common)
    list(APPEND TETHER_ALL_COMPONENTS tether_ethercat_common)
endif()
if(TARGET tether_ethercat_master)
    list(APPEND TETHER_ALL_COMPONENTS tether_ethercat_master)
endif()
if(TARGET tether_cia_profiles)
    list(APPEND TETHER_ALL_COMPONENTS tether_cia_profiles)
endif()
if(TARGET tether_device_drivers)
    list(APPEND TETHER_ALL_COMPONENTS tether_device_drivers)
endif()
if(TARGET tether_terminal_ui)
    list(APPEND TETHER_ALL_COMPONENTS tether_terminal_ui)
endif()
if(TARGET tether_fsoe)
    list(APPEND TETHER_ALL_COMPONENTS tether_fsoe)
endif()
if(TARGET tether_ethercat_slave)
    list(APPEND TETHER_ALL_COMPONENTS tether_ethercat_slave)
endif()
if(TARGET tether_simulation)
    list(APPEND TETHER_ALL_COMPONENTS tether_simulation)
endif()
if(TARGET tether_destabilizer)
    list(APPEND TETHER_ALL_COMPONENTS tether_destabilizer)
endif()
if(TARGET tether_io_protocol)
    list(APPEND TETHER_ALL_COMPONENTS tether_io_protocol)
endif()
if(TARGET tether_analysis)
    list(APPEND TETHER_ALL_COMPONENTS tether_analysis)
endif()
if(TARGET tether_automation)
    list(APPEND TETHER_ALL_COMPONENTS tether_automation)
endif()
if(TARGET tether_klipper)
    list(APPEND TETHER_ALL_COMPONENTS tether_klipper)
endif()
if(TARGET tether_klipper_http)
    list(APPEND TETHER_ALL_COMPONENTS tether_klipper_http)
endif()
if(TARGET slipspeed)
    list(APPEND TETHER_ALL_COMPONENTS slipspeed)
endif()

# Create interface library that links all components
add_library(tether INTERFACE)
target_link_libraries(tether INTERFACE ${TETHER_ALL_COMPONENTS})

# Add include directories to the interface library.
# NOTE: The build dir is listed BEFORE the source dir so that the generated
# TetherConfig.hpp (from configure_file()) takes precedence over any stale
# copy that may exist in the source tree. See .gitignore.
target_include_directories(tether INTERFACE
    $<BUILD_INTERFACE:${CMAKE_CURRENT_BINARY_DIR}/include>
    $<BUILD_INTERFACE:${CMAKE_CURRENT_BINARY_DIR}/include/tether>
    $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
    $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include/tether>
    $<INSTALL_INTERFACE:include>
    $<INSTALL_INTERFACE:include/tether>
)

# =============================================================================
# Tests
# =============================================================================
if(TETHER_BUILD_TESTS)
    enable_testing()
    add_subdirectory(tests)
endif()

# =============================================================================
# Examples
# =============================================================================
if(TETHER_BUILD_EXAMPLES)
    add_subdirectory(examples)
endif()

# =============================================================================
# Benchmarks
# =============================================================================
if(TETHER_BUILD_BENCHMARKS)
    add_subdirectory(benchmarks)
endif()

# =============================================================================
# Tools
# =============================================================================
if(TETHER_BUILD_EXTRACT_ESI)
    add_subdirectory(tools/extract_esi)
endif()
if(TETHER_BUILD_IO_CLIENT AND TETHER_BUILD_IO_PROTOCOL)
    add_subdirectory(tools/tether_io_client)
endif()

# Linux-only privilege-separation helper for CPU isolation.  It brokers the
# narrow cgroup/IRQ operations that need CAP_DAC_OVERRIDE while the real
# application executes without that broad capability.
if(CMAKE_SYSTEM_NAME STREQUAL "Linux")
    add_executable(tether-cpuisolate-wrapper tools/tether_cpuisolate_wrapper.cpp)
    set_target_properties(tether-cpuisolate-wrapper PROPERTIES
        CXX_STANDARD 23
        CXX_STANDARD_REQUIRED ON
    )

    # Empirical scheduler-isolation proof test.  It uses Linux scheduler and
    # cgroup interfaces directly and needs no EtherCAT master, but shares the
    # production cyclic primitives (IDeadlineTimer + RealtimeJitterMonitor).
    if(TARGET tether_common)
        add_executable(cpu_isolation_test
            tools/cpu_isolation_test.cpp
            src/ethercat/RealtimeJitterMonitor.cpp
        )
        target_link_libraries(cpu_isolation_test PRIVATE tether_common)
        set_target_properties(cpu_isolation_test PROPERTIES
            CXX_STANDARD 20
            CXX_STANDARD_REQUIRED ON
        )
    endif()
endif()


# =============================================================================
# Python Bindings
# =============================================================================
if(TETHER_BUILD_PYTHON_BINDINGS)
    if(TETHER_ENABLE_COVERAGE)
        message(STATUS "TETHER_ENABLE_COVERAGE=ON; skipping Python bindings to avoid unrelated build failures during coverage runs.")
        set(TETHER_BUILD_PYTHON_BINDINGS OFF CACHE BOOL "Build Python bindings" FORCE)
    else()
        # Ensure Python development files are present before trying to build bindings.
        # If not found, disable the bindings so the rest of the project can configure normally.
        find_package(Python3 COMPONENTS Interpreter Development QUIET)
        if(Python3_Development_FOUND)
            add_subdirectory(python_bindings)
        else()
            message(STATUS "Python development files or headers not found; disabling Python bindings.")
            set(TETHER_BUILD_PYTHON_BINDINGS OFF CACHE BOOL "Build Python bindings" FORCE)
        endif()
    endif()
endif()

# =============================================================================
# Installation
# =============================================================================
include(GNUInstallDirs)
include(CMakePackageConfigHelpers)

# Installed shared libraries reference each other (e.g. tether_io_protocol
# -> slipspeed / tether_automation / tether_common). Without an $ORIGIN
# rpath those transitive deps are unresolvable for external consumers of
# the installed package (find_package(Tether) in a sibling project).
# BUILD_RPATH is set too: leaf libs (no internal link deps) would
# otherwise carry no rpath at all, and the install-time RPATH_CHANGE
# cannot rewrite a missing entry — it errors out and aborts the install.
foreach(_tgt IN LISTS TETHER_ALL_TARGETS)
    if(TARGET ${_tgt})
        get_target_property(_tgt_type ${_tgt} TYPE)
        if(_tgt_type STREQUAL "SHARED_LIBRARY")
            set_target_properties(${_tgt} PROPERTIES
                BUILD_RPATH "$ORIGIN"
                INSTALL_RPATH "$ORIGIN")
        endif()
    endif()
endforeach()

if(CMAKE_SYSTEM_NAME STREQUAL "Linux")
    install(TARGETS tether-cpuisolate-wrapper RUNTIME DESTINATION ${CMAKE_INSTALL_BINDIR})
endif()

# Install all component libraries (real targets only, aliases cannot be installed)
foreach(component ${TETHER_ALL_TARGETS})
    install(TARGETS ${component}
        EXPORT TetherTargets
        LIBRARY DESTINATION ${CMAKE_INSTALL_LIBDIR}
        ARCHIVE DESTINATION ${CMAKE_INSTALL_LIBDIR}
        RUNTIME DESTINATION ${CMAKE_INSTALL_BINDIR}
        INCLUDES DESTINATION ${CMAKE_INSTALL_INCLUDEDIR}
    )
endforeach()

# Install interface library
install(TARGETS tether
    EXPORT TetherTargets
    LIBRARY DESTINATION ${CMAKE_INSTALL_LIBDIR}
    ARCHIVE DESTINATION ${CMAKE_INSTALL_LIBDIR}
    RUNTIME DESTINATION ${CMAKE_INSTALL_BINDIR}
    INCLUDES DESTINATION ${CMAKE_INSTALL_INCLUDEDIR}
)

install(DIRECTORY include/tether
    DESTINATION ${CMAKE_INSTALL_INCLUDEDIR}
)

install(FILES ${CMAKE_CURRENT_BINARY_DIR}/include/tether/TetherConfig.hpp
    DESTINATION ${CMAKE_INSTALL_INCLUDEDIR}/tether
)

# CMake package config
configure_package_config_file(
    ${CMAKE_CURRENT_SOURCE_DIR}/cmake/TetherConfig.cmake.in
    ${CMAKE_CURRENT_BINARY_DIR}/TetherConfig.cmake
    INSTALL_DESTINATION ${CMAKE_INSTALL_LIBDIR}/cmake/Tether
)

write_basic_package_version_file(
    ${CMAKE_CURRENT_BINARY_DIR}/TetherConfigVersion.cmake
    VERSION ${PROJECT_VERSION}
    COMPATIBILITY SameMajorVersion
)

install(EXPORT TetherTargets
    FILE TetherTargets.cmake
    NAMESPACE Tether::
    DESTINATION ${CMAKE_INSTALL_LIBDIR}/cmake/Tether
)

install(FILES
    ${CMAKE_CURRENT_BINARY_DIR}/TetherConfig.cmake
    ${CMAKE_CURRENT_BINARY_DIR}/TetherConfigVersion.cmake
    DESTINATION ${CMAKE_INSTALL_LIBDIR}/cmake/Tether
)

# Build-tree export: lets sibling projects find_package(Tether) against
# this build dir (Tether_DIR=<build-dir>) without installing — used e.g.
# by TetherHMI's hmi_remote.
export(EXPORT TetherTargets
    FILE ${CMAKE_CURRENT_BINARY_DIR}/TetherTargets.cmake
    NAMESPACE Tether::
)

# TetherModule.cmake — helpers for external module projects. Installed
# next to TetherConfig.cmake and copied into the build tree root so
# ${Tether_DIR}/TetherModule.cmake resolves identically for both layouts.
file(COPY ${CMAKE_CURRENT_SOURCE_DIR}/cmake/TetherModule.cmake
     DESTINATION ${CMAKE_CURRENT_BINARY_DIR})
install(FILES ${CMAKE_CURRENT_SOURCE_DIR}/cmake/TetherModule.cmake
        DESTINATION ${CMAKE_INSTALL_LIBDIR}/cmake/Tether)

# =============================================================================
# Summary
# =============================================================================
message(STATUS "")
message(STATUS "Tether Library Configuration Summary:")
message(STATUS "  Version: ${PROJECT_VERSION}")
message(STATUS "  Platform: ${CMAKE_SYSTEM_NAME}")
message(STATUS "  Build type: ${CMAKE_BUILD_TYPE}")
message(STATUS "")
message(STATUS "  Components:")
message(STATUS "    tether_common:         ${TETHER_BUILD_COMMON}")
message(STATUS "    tether_pcap:           ${TETHER_BUILD_PCAP}")
message(STATUS "    tether_hal:            ${TETHER_BUILD_HAL}")
message(STATUS "    tether_controls:       ${TETHER_BUILD_CONTROLS}")
message(STATUS "    tether_autotuning:     ${TETHER_BUILD_AUTOTUNING}")
message(STATUS "    tether_gcode:          ${TETHER_BUILD_GCODE}")
message(STATUS "    tether_export:         ${TETHER_BUILD_EXPORT}")
message(STATUS "    tether_motion_planner: ${TETHER_BUILD_MOTION_PLANNER}")
message(STATUS "    tether_kinematics:     ${TETHER_BUILD_KINEMATICS}")
message(STATUS "    tether_mesh:           ${TETHER_BUILD_MESH}")
message(STATUS "    tether_motion_control: ${TETHER_BUILD_MOTION_CONTROL}")
message(STATUS "    tether_identification: ${TETHER_BUILD_IDENTIFICATION}")
message(STATUS "    tether_ethercat_common: ${TETHER_BUILD_ETHERCAT_COMMON}")
message(STATUS "    tether_ethercat_master: ${TETHER_BUILD_ETHERCAT_MASTER}")
message(STATUS "    tether_cia_profiles:   ${TETHER_BUILD_CIA_PROFILES}")
message(STATUS "    tether_device_drivers: ${TETHER_BUILD_DEVICE_DRIVERS}")
message(STATUS "    tether_terminal_ui:    ${TETHER_BUILD_TERMINAL_UI}")
message(STATUS "    tether_fsoe:           ${TETHER_BUILD_FSOE}")
message(STATUS "    tether_ethercat_slave: ${TETHER_BUILD_ETHERCAT_SLAVE}")
message(STATUS "    tether_simulation:    ${TETHER_BUILD_SIMULATION}")
message(STATUS "    tether_io_protocol:   ${TETHER_BUILD_IO_PROTOCOL}")
message(STATUS "    tether_klipper_http:  ${TETHER_ENABLE_KLIPPER_HTTP}")
message(STATUS "")
message(STATUS "  Optional:")
message(STATUS "    Tests:           ${TETHER_BUILD_TESTS}")
message(STATUS "    Examples:        ${TETHER_BUILD_EXAMPLES}")
message(STATUS "    Benchmarks:      ${TETHER_BUILD_BENCHMARKS}")
message(STATUS "    Python bindings: ${TETHER_BUILD_PYTHON_BINDINGS}")
message(STATUS "  Shared libs:      ${TETHER_BUILD_SHARED_LIBS}")
message(STATUS "  Static libs:      ${TETHER_BUILD_STATIC_LIBS}")
message(STATUS "  Binaries:         ${TETHER_BIN_DIR}")
message(STATUS "")
