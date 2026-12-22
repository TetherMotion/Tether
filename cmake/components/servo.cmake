# Component: tether_servo
# Servo Magician testbench: test executor, rig abstraction, run persistence.
#
# Depends on tether_motion_planner (LiveTune analytic trajectories + test
# catalog) and tether_motion_control (AxisScaling / TrajectoryClock /
# StallDetector). SimRig uses the header-only simulated CiA 402 drive, so
# no io_protocol link dependency is required.

set(TETHER_SERVO_SOURCES
    ${TETHER_ROOT}/src/servo/SimRig.cpp
    ${TETHER_ROOT}/src/servo/CascadedEmulatorRig.cpp
    ${TETHER_ROOT}/src/servo/TestExecutor.cpp
    ${TETHER_ROOT}/src/servo/RunStore.cpp
    ${TETHER_ROOT}/src/servo/RunMetrics.cpp
)

# DS402Rig adapts a live EtherCAT CiA 402 fleet — only when the CiA 402
# profile library (DS402Master/CiA402Drive/CoEManager) is built.
if(TARGET tether_cia_profiles)
    list(APPEND TETHER_SERVO_SOURCES ${TETHER_ROOT}/src/servo/DS402Rig.cpp)
endif()

# machine.servo.* IO surface — only when the IO protocol library exists
# (servo.cmake is included after io_protocol.cmake in CMakeLists.txt).
if(TARGET tether_io_protocol)
    list(APPEND TETHER_SERVO_SOURCES ${TETHER_ROOT}/src/io/ServoTestService.cpp)
endif()

set(TETHER_SERVO_SOURCES_FILTERED "")
foreach(src ${TETHER_SERVO_SOURCES})
    if(EXISTS ${src})
        list(APPEND TETHER_SERVO_SOURCES_FILTERED ${src})
    endif()
endforeach()

if(NOT TETHER_SERVO_SOURCES_FILTERED)
    return()
endif()

set(_variants "")
if(TETHER_BUILD_SHARED_LIBS)
    add_library(tether_servo_shared SHARED ${TETHER_SERVO_SOURCES_FILTERED})
    list(APPEND _variants tether_servo_shared)
endif()
if(TETHER_BUILD_STATIC_LIBS)
    add_library(tether_servo_static STATIC ${TETHER_SERVO_SOURCES_FILTERED})
    list(APPEND _variants tether_servo_static)
endif()

foreach(_tgt IN LISTS _variants)
    target_include_directories(${_tgt}
        PUBLIC
            $<BUILD_INTERFACE:${TETHER_ROOT}/include>
            $<BUILD_INTERFACE:${TETHER_ROOT}/include/tether>
            $<INSTALL_INTERFACE:include>
        PRIVATE
            ${TETHER_ROOT}/src
    )

    target_link_libraries(${_tgt} PUBLIC
        tether_motion_planner
        tether_motion_control
        Threads::Threads
    )
    if(TARGET tether_io_protocol)
        target_link_libraries(${_tgt} PUBLIC tether_io_protocol)
    endif()
    if(TARGET tether_cia_profiles)
        target_link_libraries(${_tgt} PUBLIC tether_cia_profiles)
    endif()

    set_target_properties(${_tgt} PROPERTIES
        POSITION_INDEPENDENT_CODE ON
        # C++23: DS402Rig consumes CoEManager (std::expected) from
        # tether_cia_profiles when built; matches the project default.
        CXX_STANDARD 23
        CXX_STANDARD_REQUIRED ON
    )
endforeach()

if(TETHER_BUILD_SHARED_LIBS)
    add_library(tether_servo ALIAS tether_servo_shared)
    add_library(tether::servo ALIAS tether_servo_shared)
elseif(TETHER_BUILD_STATIC_LIBS)
    add_library(tether_servo ALIAS tether_servo_static)
    add_library(tether::servo ALIAS tether_servo_static)
endif()

set(TETHER_SERVO_LIBRARY tether_servo)
set(TETHER_SERVO_TARGETS ${_variants})
