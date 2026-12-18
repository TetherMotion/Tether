cmake_minimum_required(VERSION 3.16)

# Fetch GoogleTest
include(FetchContent)
FetchContent_Declare(
    googletest
    GIT_REPOSITORY https://github.com/google/googletest.git
    GIT_TAG v1.14.0
)
set(gtest_force_shared_crt ON CACHE BOOL "" FORCE)
FetchContent_MakeAvailable(googletest)

enable_testing()

# Route all test executables into bin/tests to avoid cluttering the shared bin/
# directory used by examples and tools.
if(NOT CMAKE_CONFIGURATION_TYPES)
    set(CMAKE_RUNTIME_OUTPUT_DIRECTORY "${TETHER_BIN_DIR}/tests")
else()
    foreach(cfg ${CMAKE_CONFIGURATION_TYPES})
        string(TOUPPER ${cfg} CFG)
        set(CMAKE_RUNTIME_OUTPUT_DIRECTORY_${CFG} "${TETHER_BIN_DIR}/tests")
    endforeach()
endif()

# Include GoogleTest for gtest_discover_tests
include(GoogleTest)

# Per-test timeout multiplier.  The ctest TIMEOUT property below is a
# wall-clock bound tuned for a plain Debug build; instrumented builds
# (ASAN/TSAN/coverage) and heavily-parallel ctest invocations are several
# times slower, so a hardcoded bound flakes (random tests hit Timeout under
# load).  Auto-scale to 4x when a sanitizer or coverage flag is present in
# the compiler flags; overridable via -DTETHER_TEST_TIMEOUT_SCALE=N.
set(TETHER_TEST_TIMEOUT_SCALE "" CACHE STRING
    "Per-test ctest timeout multiplier (auto-detected for instrumented builds)")
if(NOT TETHER_TEST_TIMEOUT_SCALE)
    if(CMAKE_CXX_FLAGS MATCHES "-fsanitize|--coverage|-fprofile"
            OR CMAKE_C_FLAGS MATCHES "-fsanitize|--coverage|-fprofile"
            OR CMAKE_BUILD_TYPE MATCHES "[Cc]overage")
        set(TETHER_TEST_TIMEOUT_SCALE 4)
    else()
        set(TETHER_TEST_TIMEOUT_SCALE 1)
    endif()
endif()
math(EXPR TETHER_TEST_TIMEOUT_30  "30  * ${TETHER_TEST_TIMEOUT_SCALE}")
math(EXPR TETHER_TEST_TIMEOUT_60  "60  * ${TETHER_TEST_TIMEOUT_SCALE}")
math(EXPR TETHER_TEST_TIMEOUT_120 "120 * ${TETHER_TEST_TIMEOUT_SCALE}")
math(EXPR TETHER_TEST_TIMEOUT_300 "300 * ${TETHER_TEST_TIMEOUT_SCALE}")

# gtest_discover_tests runs each test binary with --gtest_list_tests at
# build time; under ASAN+coverage on a loaded runner that can exceed the
# 5s default discovery timeout (seen on the ASAN CI job).  Scale it with
# the same instrumented-build factor.
math(EXPR TETHER_TEST_DISCOVERY_TIMEOUT "60 * ${TETHER_TEST_TIMEOUT_SCALE}")

# Test executables are not part of the default `all` target.  They are built
# only when the `tests` custom target is requested (e.g. `make tests`, `ninja tests`).
set_property(GLOBAL PROPERTY TETHER_ALL_TEST_TARGETS "")

# Wrapper around add_executable that excludes tests from the default build and
# records the target so the `tests` target can build all of them together.
function(tether_add_test_executable name)
    add_executable(${name} EXCLUDE_FROM_ALL ${ARGN})
    set_property(GLOBAL APPEND PROPERTY TETHER_ALL_TEST_TARGETS ${name})
endfunction()

# Tests are split into one executable per library/module (see create_module_test
# below). The core per-module executables (those that made up the former
# monolithic "tether_tests" binary) are always built. This option additionally
# enables optional module tests that are not part of the default suite because
# they rely on machine-specific fixtures (currently the ESI parser tests). It is
# kept so callers such as the ASAN/TSAN CI jobs can build those targets.
option(TETHER_BUILD_MODULE_TESTS "Build optional/extra per-module test executables" OFF)

file(MAKE_DIRECTORY ${CMAKE_CURRENT_SOURCE_DIR}/mocks)
file(MAKE_DIRECTORY ${CMAKE_CURRENT_SOURCE_DIR}/pcap)
file(MAKE_DIRECTORY ${CMAKE_CURRENT_SOURCE_DIR}/motion)
file(MAKE_DIRECTORY ${CMAKE_CURRENT_SOURCE_DIR}/gcode)
file(MAKE_DIRECTORY ${CMAKE_CURRENT_SOURCE_DIR}/profiles/cia402)
file(MAKE_DIRECTORY ${CMAKE_CURRENT_SOURCE_DIR}/fsoe)
file(MAKE_DIRECTORY ${CMAKE_CURRENT_SOURCE_DIR}/hal)
file(MAKE_DIRECTORY ${CMAKE_CURRENT_SOURCE_DIR}/slave_emulation)
file(MAKE_DIRECTORY ${CMAKE_CURRENT_SOURCE_DIR}/control)
file(MAKE_DIRECTORY ${CMAKE_CURRENT_SOURCE_DIR}/destabilizer)
file(MAKE_DIRECTORY ${CMAKE_CURRENT_SOURCE_DIR}/export)
file(MAKE_DIRECTORY ${CMAKE_CURRENT_SOURCE_DIR}/livetune)
file(MAKE_DIRECTORY ${CMAKE_CURRENT_SOURCE_DIR}/motion_planner)
file(MAKE_DIRECTORY ${CMAKE_CURRENT_SOURCE_DIR}/io)
file(MAKE_DIRECTORY ${CMAKE_CURRENT_SOURCE_DIR}/identification)
file(MAKE_DIRECTORY ${CMAKE_CURRENT_SOURCE_DIR}/analysis)

# Helper function to create module test executable
function(create_module_test MODULE_NAME SOURCES LIBS DEFINITIONS)
    list(FILTER SOURCES EXCLUDE REGEX ".*main\\.cpp$")
    list(FILTER SOURCES EXCLUDE REGEX ".*mocks_private/.*")

    tether_add_test_executable(tether_${MODULE_NAME}_tests
        main.cpp
        ${SOURCES}
    )

    target_include_directories(tether_${MODULE_NAME}_tests PRIVATE
        ${CMAKE_CURRENT_SOURCE_DIR}
        ${CMAKE_CURRENT_SOURCE_DIR}/mocks
        ${CMAKE_CURRENT_SOURCE_DIR}/mocks/esp
        ${CMAKE_CURRENT_SOURCE_DIR}/../include
        ${CMAKE_CURRENT_SOURCE_DIR}/../include/tether
        ${CMAKE_CURRENT_SOURCE_DIR}/../include/tether/export
        ${CMAKE_CURRENT_SOURCE_DIR}/../include/tether/livetune
        ${CMAKE_CURRENT_SOURCE_DIR}/../include/tether/motion_planner
        ${CMAKE_CURRENT_SOURCE_DIR}/../src
    )

    target_link_libraries(tether_${MODULE_NAME}_tests PRIVATE
        ${LIBS}
        GTest::gtest
        GTest::gtest_main
        GTest::gmock
        GTest::gmock_main
    )

    target_compile_definitions(tether_${MODULE_NAME}_tests PRIVATE
        GCODE_STANDALONE_CAPI=1
        TETHER_ENABLE_ETHERCAT=1
        TETHER_COMPILE_MASTER=1
        TEST_PROJECT_ROOT=\"${CMAKE_SOURCE_DIR}\"
        ${DEFINITIONS}
    )

    gtest_discover_tests(tether_${MODULE_NAME}_tests PROPERTIES DISCOVERY_TIMEOUT ${TETHER_TEST_DISCOVERY_TIMEOUT} TIMEOUT ${TETHER_TEST_TIMEOUT_30})
endfunction()

# Like create_module_test but with a custom per-test timeout (seconds).
function(create_module_test_timeout MODULE_NAME SOURCES LIBS DEFINITIONS TEST_TIMEOUT)
    list(FILTER SOURCES EXCLUDE REGEX ".*main\\.cpp$")
    list(FILTER SOURCES EXCLUDE REGEX ".*mocks_private/.*")

    tether_add_test_executable(tether_${MODULE_NAME}_tests
        main.cpp
        ${SOURCES}
    )

    target_include_directories(tether_${MODULE_NAME}_tests PRIVATE
        ${CMAKE_CURRENT_SOURCE_DIR}
        ${CMAKE_CURRENT_SOURCE_DIR}/mocks
        ${CMAKE_CURRENT_SOURCE_DIR}/mocks/esp
        ${CMAKE_CURRENT_SOURCE_DIR}/../include
        ${CMAKE_CURRENT_SOURCE_DIR}/../include/tether
        ${CMAKE_CURRENT_SOURCE_DIR}/../include/tether/export
        ${CMAKE_CURRENT_SOURCE_DIR}/../include/tether/livetune
        ${CMAKE_CURRENT_SOURCE_DIR}/../include/tether/motion_planner
        ${CMAKE_CURRENT_SOURCE_DIR}/../src
    )

    target_link_libraries(tether_${MODULE_NAME}_tests PRIVATE
        ${LIBS}
        GTest::gtest
        GTest::gtest_main
        GTest::gmock
        GTest::gmock_main
    )

    target_compile_definitions(tether_${MODULE_NAME}_tests PRIVATE
        GCODE_STANDALONE_CAPI=1
        TETHER_ENABLE_ETHERCAT=1
        TETHER_COMPILE_MASTER=1
        TEST_PROJECT_ROOT=\"${CMAKE_SOURCE_DIR}\"
        ${DEFINITIONS}
    )

    math(EXPR _scaled_test_timeout "${TEST_TIMEOUT} * ${TETHER_TEST_TIMEOUT_SCALE}")
    gtest_discover_tests(tether_${MODULE_NAME}_tests PROPERTIES DISCOVERY_TIMEOUT ${TETHER_TEST_DISCOVERY_TIMEOUT} TIMEOUT ${_scaled_test_timeout})
endfunction()

# Collect test sources by module
# Control test sources split by sub-area
set(CONTROL_TEST_LIBS "tether_common;tether_hal;tether_gcode;tether_motion_control;tether_motion_planner;tether_controls;tether_autotuning;tether_export;tether_ethercat_common;tether_ethercat_master;tether_ethercat_slave;tether_simulation;tether_destabilizer")
set(CONTROL_CORE_SOURCES
    "${CMAKE_CURRENT_SOURCE_DIR}/control/ControlTests.cpp"
    "${CMAKE_CURRENT_SOURCE_DIR}/control/FractionalPIDTests.cpp"
    "${CMAKE_CURRENT_SOURCE_DIR}/control/PIDControllersTests.cpp"
    "${CMAKE_CURRENT_SOURCE_DIR}/control/MatrixUtilsTests.cpp"
    "${CMAKE_CURRENT_SOURCE_DIR}/control/test_controllers.cpp"
    "${CMAKE_CURRENT_SOURCE_DIR}/control/test_scurve_ramper.cpp"
    "${CMAKE_CURRENT_SOURCE_DIR}/control/test_jog_controller.cpp"
    "${CMAKE_CURRENT_SOURCE_DIR}/control/test_classical_tuning_factory.cpp"
    "${CMAKE_CURRENT_SOURCE_DIR}/control/test_setpoint_conditioner.cpp"
    "${CMAKE_CURRENT_SOURCE_DIR}/control/test_loop_pacer.cpp"
    "${CMAKE_CURRENT_SOURCE_DIR}/control/test_servo_axis_lqi_backend.cpp"
)
set(CONTROL_EXTRUSION_SOURCES
    "${CMAKE_CURRENT_SOURCE_DIR}/control/test_power_law_rheology.cpp"
    "${CMAKE_CURRENT_SOURCE_DIR}/control/test_extrusion_pressure_models.cpp"
    "${CMAKE_CURRENT_SOURCE_DIR}/control/test_flow_adaptive_heater.cpp"
    "${CMAKE_CURRENT_SOURCE_DIR}/control/test_deconvolution_controllers.cpp"
    "${CMAKE_CURRENT_SOURCE_DIR}/control/test_pressure_advance_calibrator.cpp"
    "${CMAKE_CURRENT_SOURCE_DIR}/control/test_flow_rate_analyzer.cpp"
)
set(CONTROL_COMPOSITE_SOURCES
    "${CMAKE_CURRENT_SOURCE_DIR}/control/CompositeControllersTests.cpp"
    "${CMAKE_CURRENT_SOURCE_DIR}/control/StateSpaceControllersTests.cpp"
)
set(CONTROL_ROBUST_SOURCES
    "${CMAKE_CURRENT_SOURCE_DIR}/control/RobustControllersTests.cpp"
    "${CMAKE_CURRENT_SOURCE_DIR}/control/LearningControllersTests.cpp"
)
set(CONTROL_QFT_SOURCES
    "${CMAKE_CURRENT_SOURCE_DIR}/control/test_QFT_coverage.cpp"
    "${CMAKE_CURRENT_SOURCE_DIR}/control/autotuning/QFTTests.cpp"
)
set(CONTROL_THERMAL_SOURCES
    "${CMAKE_CURRENT_SOURCE_DIR}/control/OvenControllerTests.cpp"
    "${CMAKE_CURRENT_SOURCE_DIR}/control/OvenGradientControllerTests.cpp"
    "${CMAKE_CURRENT_SOURCE_DIR}/control/SensorLinearizationTests.cpp"
    "${CMAKE_CURRENT_SOURCE_DIR}/control/ThermocoupleSplineTests.cpp"
    "${CMAKE_CURRENT_SOURCE_DIR}/control/ThermocoupleExactTests.cpp"
    "${CMAKE_CURRENT_SOURCE_DIR}/control/ThermalCurveTests.cpp"
)
set(CONTROL_AUTOTUNING_SOURCES
    "${CMAKE_CURRENT_SOURCE_DIR}/control/autotuning/AdaptiveMethodsTests.cpp"
    "${CMAKE_CURRENT_SOURCE_DIR}/control/autotuning/AutotuningFrameworkTests.cpp"
    "${CMAKE_CURRENT_SOURCE_DIR}/control/autotuning/ClassicalTuningMethodsTests.cpp"
    "${CMAKE_CURRENT_SOURCE_DIR}/control/autotuning/HybridMethodsTests.cpp"
    "${CMAKE_CURRENT_SOURCE_DIR}/control/autotuning/IndustrialAutotunersTests.cpp"
    "${CMAKE_CURRENT_SOURCE_DIR}/control/autotuning/LQRTuningTests.cpp"
    "${CMAKE_CURRENT_SOURCE_DIR}/control/autotuning/ModelBasedMethodsTests.cpp"
    "${CMAKE_CURRENT_SOURCE_DIR}/control/autotuning/MuSynthesisTests.cpp"
    "${CMAKE_CURRENT_SOURCE_DIR}/control/autotuning/OptimizationAlgorithmsTests.cpp"
    "${CMAKE_CURRENT_SOURCE_DIR}/control/autotuning/SlidingModeControlTests.cpp"
    "${CMAKE_CURRENT_SOURCE_DIR}/control/autotuning/test_IndustrialAutotuners_coverage.cpp"
    "${CMAKE_CURRENT_SOURCE_DIR}/control/autotuning/test_LQRTuning_coverage.cpp"
)
file(GLOB CONTROL_AUTOTUNING_METHODS_SOURCES_CLASSICAL "${CMAKE_CURRENT_SOURCE_DIR}/control/autotuning/classical/*.cpp")
file(GLOB CONTROL_AUTOTUNING_METHODS_SOURCES_MODEL_BASED "${CMAKE_CURRENT_SOURCE_DIR}/control/autotuning/model_based/*.cpp")
set(CONTROL_AUTOTUNING_METHODS_SOURCES ${CONTROL_AUTOTUNING_METHODS_SOURCES_CLASSICAL} ${CONTROL_AUTOTUNING_METHODS_SOURCES_MODEL_BASED})
file(GLOB_RECURSE DC_TEST_SOURCES "${CMAKE_CURRENT_SOURCE_DIR}/dc/*.cpp")
file(GLOB_RECURSE DESTABILIZER_TEST_SOURCES "${CMAKE_CURRENT_SOURCE_DIR}/destabilizer/*.cpp")
# GCode test sources split by sub-area
set(GCODE_LEXER_PARSER_SOURCES
    "${CMAKE_CURRENT_SOURCE_DIR}/gcode/GCodeLexerTests.cpp"
    "${CMAKE_CURRENT_SOURCE_DIR}/gcode/GCodeParserTests.cpp"
    "${CMAKE_CURRENT_SOURCE_DIR}/gcode/GCodeOCodesTests.cpp"
    "${CMAKE_CURRENT_SOURCE_DIR}/gcode/test_gcode_parser.cpp"
)
set(GCODE_INTERPOLATION_SOURCES
    "${CMAKE_CURRENT_SOURCE_DIR}/gcode/InterpolationStrategyTests.cpp"
    "${CMAKE_CURRENT_SOURCE_DIR}/gcode/MotionPrecomputeTests.cpp"
    "${CMAKE_CURRENT_SOURCE_DIR}/gcode/PlotSamplingTests.cpp"
    "${CMAKE_CURRENT_SOURCE_DIR}/gcode/ProjectionRegressionTests.cpp"
)
set(GCODE_TYPES_VARIABLES_SOURCES
    "${CMAKE_CURRENT_SOURCE_DIR}/gcode/test_gcode_analysis_coverage.cpp"
    "${CMAKE_CURRENT_SOURCE_DIR}/gcode/GCodeTypesTests.cpp"
    "${CMAKE_CURRENT_SOURCE_DIR}/gcode/GCodeVariablesTests.cpp"
    "${CMAKE_CURRENT_SOURCE_DIR}/gcode/test_CoordinateTransform.cpp"
    "${CMAKE_CURRENT_SOURCE_DIR}/gcode/test_CoordinateSystemManager.cpp"
    "${CMAKE_CURRENT_SOURCE_DIR}/gcode/test_GCodeInterpreter.cpp"
    "${CMAKE_CURRENT_SOURCE_DIR}/gcode/GCodeMarlinMCodeTests.cpp"
    "${CMAKE_CURRENT_SOURCE_DIR}/gcode/GCodeMirrorDialectTests.cpp"
    "${CMAKE_CURRENT_SOURCE_DIR}/gcode/test_PlanningSegmentBuilder.cpp"
)
set(GCODE_EXPORT_SOURCES
    "${CMAKE_CURRENT_SOURCE_DIR}/gcode/ExportTests.cpp"
)
file(GLOB_RECURSE HAL_TEST_SOURCES "${CMAKE_CURRENT_SOURCE_DIR}/hal/*.cpp")
file(GLOB_RECURSE PCAP_TEST_SOURCES "${CMAKE_CURRENT_SOURCE_DIR}/pcap/*.cpp")
# IO test sources split by sub-area
set(IO_PROTOCOL_SOURCES
    "${CMAKE_CURRENT_SOURCE_DIR}/io/test_io_protocol.cpp"
    "${CMAKE_CURRENT_SOURCE_DIR}/io/test_io_protocol_extra.cpp"
    "${CMAKE_CURRENT_SOURCE_DIR}/io/test_io_schema.cpp"
    "${CMAKE_CURRENT_SOURCE_DIR}/io/test_io_schema_wire.cpp"
    "${CMAKE_CURRENT_SOURCE_DIR}/io/test_io_schema_catalog.cpp"
    "${CMAKE_CURRENT_SOURCE_DIR}/io/test_io_schema_value_wire.cpp"
    "${CMAKE_CURRENT_SOURCE_DIR}/io/test_io_schema_negotiation.cpp"
    "${CMAKE_CURRENT_SOURCE_DIR}/io/test_io_schema_value.cpp"
    "${CMAKE_CURRENT_SOURCE_DIR}/io/test_io_cia402_profile.cpp"
    "${CMAKE_CURRENT_SOURCE_DIR}/io/test_io_sim402_servo.cpp"
    "${CMAKE_CURRENT_SOURCE_DIR}/io/test_io_wire_contract.cpp"
    "${CMAKE_CURRENT_SOURCE_DIR}/io/test_io_malformed.cpp"
    "${CMAKE_CURRENT_SOURCE_DIR}/io/test_io_monitored_remote.cpp"
    "${CMAKE_CURRENT_SOURCE_DIR}/io/test_io_schema_value_builder.cpp"
    "${CMAKE_CURRENT_SOURCE_DIR}/io/test_io_schema_layout.cpp"
    "${CMAKE_CURRENT_SOURCE_DIR}/io/test_io_producer_helpers.cpp"
)
set(IO_TRANSPORT_SOURCES
    "${CMAKE_CURRENT_SOURCE_DIR}/io/test_io_receive_buffer.cpp"
    "${CMAKE_CURRENT_SOURCE_DIR}/io/test_io_session.cpp"
    "${CMAKE_CURRENT_SOURCE_DIR}/io/test_io_session_integration.cpp"
    "${CMAKE_CURRENT_SOURCE_DIR}/io/test_io_client_integration.cpp"
    "${CMAKE_CURRENT_SOURCE_DIR}/io/test_io_peer_calls.cpp"
    "${CMAKE_CURRENT_SOURCE_DIR}/io/test_io_input_stream.cpp"
    "${CMAKE_CURRENT_SOURCE_DIR}/io/test_io_input_stream_errors.cpp"
    "${CMAKE_CURRENT_SOURCE_DIR}/io/test_io_tcp_transport.cpp"
    "${CMAKE_CURRENT_SOURCE_DIR}/io/test_io_serial_transport.cpp"
    "${CMAKE_CURRENT_SOURCE_DIR}/io/test_io_slip_transport.cpp"
    "${CMAKE_CURRENT_SOURCE_DIR}/io/test_io_ws_transport.cpp"
    "${CMAKE_CURRENT_SOURCE_DIR}/io/test_io_pipe_transport.cpp"
    "${CMAKE_CURRENT_SOURCE_DIR}/io/test_io_ring_stream.cpp"
    "${CMAKE_CURRENT_SOURCE_DIR}/io/test_io_correlation.cpp"
    "${CMAKE_CURRENT_SOURCE_DIR}/io/test_io_spi.cpp"
)
set(IO_SERVICES_SOURCES
    "${CMAKE_CURRENT_SOURCE_DIR}/io/test_io_event_journal.cpp"
    "${CMAKE_CURRENT_SOURCE_DIR}/io/test_io_registry.cpp"
    "${CMAKE_CURRENT_SOURCE_DIR}/io/test_io_registry_extra.cpp"
    "${CMAKE_CURRENT_SOURCE_DIR}/io/test_io_server_integration.cpp"
    "${CMAKE_CURRENT_SOURCE_DIR}/io/test_io_datalogging.cpp"
    "${CMAKE_CURRENT_SOURCE_DIR}/io/test_io_datalogging_extra.cpp"
    "${CMAKE_CURRENT_SOURCE_DIR}/io/test_io_threshold_filter.cpp"
    "${CMAKE_CURRENT_SOURCE_DIR}/io/test_io_threshold_filter_extra.cpp"
    "${CMAKE_CURRENT_SOURCE_DIR}/io/test_io_jog_exposer.cpp"
    "${CMAKE_CURRENT_SOURCE_DIR}/io/test_io_machine_control.cpp"
    "${CMAKE_CURRENT_SOURCE_DIR}/io/test_io_machine_service.cpp"
    "${CMAKE_CURRENT_SOURCE_DIR}/io/test_io_machine_fuzz.cpp"
    "${CMAKE_CURRENT_SOURCE_DIR}/io/test_io_simulated_params.cpp"
)
set(IO_TEST_SOURCES ${IO_PROTOCOL_SOURCES} ${IO_TRANSPORT_SOURCES} ${IO_SERVICES_SOURCES})
file(GLOB_RECURSE MOTION_TEST_SOURCES "${CMAKE_CURRENT_SOURCE_DIR}/motion/*.cpp")
# Motion planner test sources split by sub-area
set(MOTION_PLANNER_LIBS "tether_common;tether_motion_control;tether_motion_planner;tether_ethercat_common;tether_gcode;tether_export")
set(MOTION_PLANNER_CURVES_SOURCES
    "${CMAKE_CURRENT_SOURCE_DIR}/motion_planner/MathTypesTest.cpp"
)
# NOTE: NURBSCurveTest.cpp and BezierCurveTest.cpp removed — they tested
# the old templated NURBSCurve/BezierCurve which have been replaced by
# tether::motion::NurbsCurve. The new geometry is covered by
# tether_motion_geometry_tests.
set(MOTION_PLANNER_BLEND_SOURCES
    "${CMAKE_CURRENT_SOURCE_DIR}/motion_planner/DebugSCurveTest.cpp"
)
# NOTE: ScoringBlendTests, MotionPlannerArcBlendTests, MixedTransitionTests,
# CornerLimitTests, NegativeToleranceTest, RegressionTests, VelocityProfilerTest,
# BlendVisualRegressionTests removed — they tested the old
# BlendConfig/PathBuilder/CornerBlending stack which has been replaced by
# tether::motion::PathBlender/BlendSolver. The new blend stack is covered by
# tether_motion_blend_new_tests.
set(MOTION_PLANNER_INTEGRATION_SOURCES
    "${CMAKE_CURRENT_SOURCE_DIR}/motion_planner/test_GCodeAdapter_coverage.cpp"
    "${CMAKE_CURRENT_SOURCE_DIR}/motion_planner/Phase5IntegrationTest.cpp"
    "${CMAKE_CURRENT_SOURCE_DIR}/motion_planner/PHFastPathTest.cpp"
    "${CMAKE_CURRENT_SOURCE_DIR}/motion_planner/DebugSCurveTest2.cpp"
    "${CMAKE_CURRENT_SOURCE_DIR}/motion_planner/AnalyticalTOPPRATest.cpp"
    "${CMAKE_CURRENT_SOURCE_DIR}/motion_planner/ToppraAuditTest.cpp"
    "${CMAKE_CURRENT_SOURCE_DIR}/motion_planner/ParetoTimeEnergyTest.cpp"
    "${CMAKE_CURRENT_SOURCE_DIR}/motion_planner/ForwardPassTest.cpp"
    "${CMAKE_CURRENT_SOURCE_DIR}/motion_planner/ExactEnvelopeTest.cpp"
    "${CMAKE_CURRENT_SOURCE_DIR}/motion_planner/ExactScalarToppraTest.cpp"
    "${CMAKE_CURRENT_SOURCE_DIR}/motion_planner/SnapSpaceContractTest.cpp"
    "${CMAKE_CURRENT_SOURCE_DIR}/motion_planner/SnapBrakingOracleTest.cpp"
    "${CMAKE_CURRENT_SOURCE_DIR}/motion_planner/DiagTest.cpp"
    "${CMAKE_CURRENT_SOURCE_DIR}/motion_planner/VelocityProfileTest.cpp"
    "${CMAKE_CURRENT_SOURCE_DIR}/motion_planner/RoundedSquareGCodeTest.cpp"
    "${CMAKE_CURRENT_SOURCE_DIR}/motion_planner/OutsideCircleBlendTest.cpp"
    "${CMAKE_CURRENT_SOURCE_DIR}/motion_planner/PlannerScenarioIntegrationTests.cpp"
    "${CMAKE_CURRENT_SOURCE_DIR}/motion_planner/CoupledFeedforwardConstraintTests.cpp"
    "${CMAKE_CURRENT_SOURCE_DIR}/motion_planner/test_gcode_ir_compiler.cpp"
)
# Analytical extrusion compensation tests (linear PressureAdvance, power-law PressureAdvance, Cross-WLF PressureAdvance,
# LTI/LPV deconvolution, state-space LPV, flow-adaptive heater, thermal observer).
# These need tether_controls for PressureFlowLut/CrossWlfRheology.
set(MOTION_PLANNER_ANALYTICAL_EXTRUSION_LIBS
    "tether_common;tether_motion_control;tether_motion_planner;tether_controls;tether_ethercat_common")
set(MOTION_PLANNER_ANALYTICAL_EXTRUSION_SOURCES
    "${CMAKE_CURRENT_SOURCE_DIR}/motion_planner/test_analytical_extrusion.cpp"
    "${CMAKE_CURRENT_SOURCE_DIR}/motion_planner/test_analytical_extrusion_gcode.cpp"
)
# NOTE: MotionPlannerIntegrationTest.cpp removed — it tested the old
# PiecewiseBezierPath/PathBuilder/CornerAnalyzer stack.
# Motion livetune test sources split by sub-area
set(LIVETUNE_LIBS "tether_common;tether_motion_control;tether_motion_planner;tether_ethercat_common;tether_identification")
set(LIVETUNE_CORE_SOURCES
    "${CMAKE_CURRENT_SOURCE_DIR}/livetune/test_OnlineTuner.cpp"
    "${CMAKE_CURRENT_SOURCE_DIR}/livetune/test_OnlineTuner_coverage.cpp"
    "${CMAKE_CURRENT_SOURCE_DIR}/livetune/test_TrajectorySampleConverter.cpp"
    "${CMAKE_CURRENT_SOURCE_DIR}/livetune/test_CertifiedContourError.cpp"
    "${CMAKE_CURRENT_SOURCE_DIR}/livetune/test_CertifiedCornerDetection.cpp"
    "${CMAKE_CURRENT_SOURCE_DIR}/livetune/test_CurvatureAwareLimiter.cpp"
    "${CMAKE_CURRENT_SOURCE_DIR}/livetune/test_CertifiedSuggestionSolver.cpp"
    "${CMAKE_CURRENT_SOURCE_DIR}/livetune/test_OnlineReblender.cpp"
    "${CMAKE_CURRENT_SOURCE_DIR}/livetune/test_ProfileReplanner.cpp"
    "${CMAKE_CURRENT_SOURCE_DIR}/livetune/test_CertifiedLiveTuneHeader.cpp"
    "${CMAKE_CURRENT_SOURCE_DIR}/livetune/test_PathEvaluator.cpp"
    "${CMAKE_CURRENT_SOURCE_DIR}/livetune/test_PathRelativeFFT.cpp"
    "${CMAKE_CURRENT_SOURCE_DIR}/livetune/test_KdeDerivativeAnalyzer.cpp"
    "${CMAKE_CURRENT_SOURCE_DIR}/livetune/test_kde_coverage.cpp"
    "${CMAKE_CURRENT_SOURCE_DIR}/livetune/test_dependence_analyzer.cpp"
)
set(LIVETUNE_MACHINE_SOURCES
    "${CMAKE_CURRENT_SOURCE_DIR}/livetune/test_MachineTester.cpp"
    "${CMAKE_CURRENT_SOURCE_DIR}/livetune/test_MachineTesterTrajectories.cpp"
    "${CMAKE_CURRENT_SOURCE_DIR}/livetune/test_AnalyticTrajectories.cpp"
    "${CMAKE_CURRENT_SOURCE_DIR}/livetune/test_ServoTestCatalog.cpp"
    "${CMAKE_CURRENT_SOURCE_DIR}/livetune/test_GCodeGenerator.cpp"
    "${CMAKE_CURRENT_SOURCE_DIR}/livetune/test_GCodePatterns_coverage.cpp"
)
set(LIVETUNE_IDENTIFICATION_SOURCES
    "${CMAKE_CURRENT_SOURCE_DIR}/livetune/test_SystemIdentifier.cpp"
    "${CMAKE_CURRENT_SOURCE_DIR}/livetune/test_SystemIdentifierAnalysis.cpp"
    "${CMAKE_CURRENT_SOURCE_DIR}/livetune/test_ModelIdentificationAdvanced.cpp"
    "${CMAKE_CURRENT_SOURCE_DIR}/livetune/test_PerformanceHeatmap.cpp"
    "${CMAKE_CURRENT_SOURCE_DIR}/livetune/test_TestDataExporter.cpp"
    "${CMAKE_CURRENT_SOURCE_DIR}/livetune/test_SvgExporter.cpp"
    "${CMAKE_CURRENT_SOURCE_DIR}/livetune/test_KdeSvgRenderer.cpp"
)
# Simulation test sources split by sub-area
set(SIMULATION_SYSTEMS_SOURCES
    "${CMAKE_CURRENT_SOURCE_DIR}/simulation/test_simulation_systems.cpp"
)
set(SIMULATION_ENGINE_SOURCES
    "${CMAKE_CURRENT_SOURCE_DIR}/simulation/test_simulation_engine.cpp"
    "${CMAKE_CURRENT_SOURCE_DIR}/simulation/test_simulation_metadata_and_initial_response.cpp"
)
file(GLOB_RECURSE SLAVE_TEST_SOURCES "${CMAKE_CURRENT_SOURCE_DIR}/slave/*.cpp")
file(GLOB_RECURSE SII_TEST_SOURCES "${CMAKE_CURRENT_SOURCE_DIR}/sii/*.cpp")
file(GLOB_RECURSE ESI_TEST_SOURCES "${CMAKE_CURRENT_SOURCE_DIR}/esi/*.cpp")
file(GLOB_RECURSE MAILBOX_TEST_SOURCES "${CMAKE_CURRENT_SOURCE_DIR}/mailbox/*.cpp")
# Slave emulation test sources split by sub-area
set(SLAVE_EMULATION_LIBS "tether_common;tether_pcap;tether_ethercat_common;tether_ethercat_slave;tether_ethercat_master;tether_cia_profiles")
set(SLAVE_EMULATION_CORE_SOURCES
    "${CMAKE_CURRENT_SOURCE_DIR}/slave_emulation/test_EtherCATSlaveEmulator_coverage.cpp"
    "${CMAKE_CURRENT_SOURCE_DIR}/slave_emulation/test_SlaveCore_coverage.cpp"
)
set(SLAVE_EMULATION_ETG5000_SOURCES
    "${CMAKE_CURRENT_SOURCE_DIR}/slave_emulation/test_ETG5000_coverage.cpp"
    "${CMAKE_CURRENT_SOURCE_DIR}/slave_emulation/test_ETG5000_coverage2.cpp"
    "${CMAKE_CURRENT_SOURCE_DIR}/slave_emulation/test_ETG5000ModularDevice.cpp"
)
set(SLAVE_EMULATION_PROFILES_SOURCES
    "${CMAKE_CURRENT_SOURCE_DIR}/slave_emulation/test_slave_profiles_full.cpp"
    "${CMAKE_CURRENT_SOURCE_DIR}/slave_emulation/test_beckhoff_exact_behavior.cpp"
    "${CMAKE_CURRENT_SOURCE_DIR}/slave_emulation/test_PcapLogger_coverage.cpp"
    "${CMAKE_CURRENT_SOURCE_DIR}/slave_emulation/test_cia4xx_profiles.cpp"
    "${CMAKE_CURRENT_SOURCE_DIR}/slave_emulation/test_slave_logger.cpp"
    "${CMAKE_CURRENT_SOURCE_DIR}/slave_emulation/test_watchdog_sii.cpp"
)
file(GLOB_RECURSE EXPORT_TEST_SOURCES "${CMAKE_CURRENT_SOURCE_DIR}/export/*.cpp")
file(GLOB_RECURSE LIVETUNE_TEST_SOURCES "${CMAKE_CURRENT_SOURCE_DIR}/livetune/*.cpp")
# livetune tests are split into explicit sub-area binaries above; keep the
# catch-all for any stray files not on those lists so nothing is compiled
# (or linked) twice.
list(REMOVE_ITEM LIVETUNE_TEST_SOURCES
    ${LIVETUNE_CORE_SOURCES} ${LIVETUNE_MACHINE_SOURCES} ${LIVETUNE_IDENTIFICATION_SOURCES})
file(GLOB_RECURSE PLATFORM_TEST_SOURCES "${CMAKE_CURRENT_SOURCE_DIR}/platform/*.cpp")
# Deadline-timer tests measure real time — under `ctest -jN` CPU contention
# they flake.  They are built as tether_platform_serial_tests (RUN_SERIAL)
# instead; keep them out of the parallel platform binary.
list(FILTER PLATFORM_TEST_SOURCES EXCLUDE REGEX "test_deadline_timer\\.cpp$")
file(GLOB_RECURSE MOCKS_TEST_SOURCES "${CMAKE_CURRENT_SOURCE_DIR}/mocks/*.cpp")

# Per-profile test sources (split from monolithic PROFILES_TEST_SOURCES)
file(GLOB CIA301_TEST_SOURCES "${CMAKE_CURRENT_SOURCE_DIR}/profiles/cia301/*.cpp")
file(GLOB CIA401_TEST_SOURCES "${CMAKE_CURRENT_SOURCE_DIR}/profiles/cia401/*.cpp")
# CiA402 test sources split by sub-area
set(CIA402_PROFILE_LIBS "tether_common;tether_ethercat_common;tether_ethercat_slave;tether_ethercat_master;tether_cia_profiles;tether_motion_control;tether_device_drivers")
set(CIA402_STATE_SOURCES
    "${CMAKE_CURRENT_SOURCE_DIR}/profiles/cia402/test_CiA402StateMachine.cpp"
    "${CMAKE_CURRENT_SOURCE_DIR}/profiles/cia402/test_CiA402StateMachine_coverage.cpp"
    "${CMAKE_CURRENT_SOURCE_DIR}/profiles/cia402/test_cia402_state_machine.cpp"
    "${CMAKE_CURRENT_SOURCE_DIR}/profiles/cia402/test_set_preop_retry.cpp"
    "${CMAKE_CURRENT_SOURCE_DIR}/profiles/cia402/test_set_preop_fault_diagnose.cpp"
    "${CMAKE_CURRENT_SOURCE_DIR}/profiles/cia402/test_set_preop_fallback.cpp"
)
set(CIA402_HOMING_SOURCES
    "${CMAKE_CURRENT_SOURCE_DIR}/profiles/cia402/test_HomingStateMachine.cpp"
    "${CMAKE_CURRENT_SOURCE_DIR}/profiles/cia402/test_HomingHandler.cpp"
    "${CMAKE_CURRENT_SOURCE_DIR}/profiles/cia402/test_HomingHandler_coverage.cpp"
    "${CMAKE_CURRENT_SOURCE_DIR}/profiles/cia402/test_HomingMethods_coverage.cpp"
    "${CMAKE_CURRENT_SOURCE_DIR}/profiles/cia402/test_TorqueHomingController.cpp"
    "${CMAKE_CURRENT_SOURCE_DIR}/profiles/cia402/test_SensorlessTorqueHoming.cpp"
)
set(CIA402_MOTION_SOURCES
    "${CMAKE_CURRENT_SOURCE_DIR}/profiles/cia402/test_MotionController_coverage.cpp"
    "${CMAKE_CURRENT_SOURCE_DIR}/profiles/cia402/test_MotionProfile.cpp"
    "${CMAKE_CURRENT_SOURCE_DIR}/profiles/cia402/test_MultiAxisPath.cpp"
    "${CMAKE_CURRENT_SOURCE_DIR}/profiles/cia402/test_ElectronicGearing.cpp"
)
set(CIA402_MOTOR_SOURCES
    "${CMAKE_CURRENT_SOURCE_DIR}/profiles/cia402/test_AdvancedMotorModel.cpp"
    "${CMAKE_CURRENT_SOURCE_DIR}/profiles/cia402/test_motor_model_full.cpp"
    "${CMAKE_CURRENT_SOURCE_DIR}/profiles/cia402/test_PIDController.cpp"
)
set(CIA402_COVERAGE_SOURCES
    "${CMAKE_CURRENT_SOURCE_DIR}/profiles/test_CiA402_coverage.cpp"
    "${CMAKE_CURRENT_SOURCE_DIR}/profiles/cia402/test_CiA402Axis_coverage.cpp"
    "${CMAKE_CURRENT_SOURCE_DIR}/profiles/cia402/test_EtherCATBackend_coverage.cpp"
    "${CMAKE_CURRENT_SOURCE_DIR}/profiles/cia402/test_CiA402DrivePDO.cpp"
    "${CMAKE_CURRENT_SOURCE_DIR}/profiles/cia402/test_60xxParameters.cpp"
    "${CMAKE_CURRENT_SOURCE_DIR}/profiles/cia402/test_cia402_pdo_fallback.cpp"
    "${CMAKE_CURRENT_SOURCE_DIR}/profiles/cia402/test_cia402_protocol.cpp"
    "${CMAKE_CURRENT_SOURCE_DIR}/profiles/cia402/test_ds402_master_loop.cpp"
    "${CMAKE_CURRENT_SOURCE_DIR}/profiles/cia402/test_dynadrive_controller.cpp"
    "${CMAKE_CURRENT_SOURCE_DIR}/profiles/cia402/test_cia402_drive_wire.cpp"
)
if(TETHER_DRIVE_AS715N)
    list(APPEND CIA402_COVERAGE_SOURCES
        "${CMAKE_CURRENT_SOURCE_DIR}/profiles/cia402/test_as715n_pdo_utils.cpp"
        "${CMAKE_CURRENT_SOURCE_DIR}/profiles/test_drives_as715n.cpp"
        "${CMAKE_CURRENT_SOURCE_DIR}/profiles/test_as715n_errc11_integration.cpp"
    )
endif()
if(TETHER_DRIVE_SYNAPTICON)
    list(APPEND CIA402_COVERAGE_SOURCES
        "${CMAKE_CURRENT_SOURCE_DIR}/profiles/test_synapticon_brake_control.cpp"
    )
endif()
file(GLOB CIA404_TEST_SOURCES "${CMAKE_CURRENT_SOURCE_DIR}/profiles/cia404/*.cpp")
file(GLOB CIA405_TEST_SOURCES "${CMAKE_CURRENT_SOURCE_DIR}/profiles/cia405/*.cpp")
list(APPEND CIA405_TEST_SOURCES
    "${CMAKE_CURRENT_SOURCE_DIR}/profiles/test_slave_profiles_extra.cpp"
    "${CMAKE_CURRENT_SOURCE_DIR}/profiles/test_slave_profile_no_global_state.cpp"
)
file(GLOB CIA406_TEST_SOURCES "${CMAKE_CURRENT_SOURCE_DIR}/profiles/cia406/*.cpp")
file(GLOB CIA408_TEST_SOURCES "${CMAKE_CURRENT_SOURCE_DIR}/profiles/cia408/*.cpp")
file(GLOB CIA410_TEST_SOURCES "${CMAKE_CURRENT_SOURCE_DIR}/profiles/cia410/*.cpp")
file(GLOB CIA417_TEST_SOURCES "${CMAKE_CURRENT_SOURCE_DIR}/profiles/cia417/*.cpp")
list(APPEND CIA417_TEST_SOURCES
    "${CMAKE_CURRENT_SOURCE_DIR}/profiles/test_CiA430_CiA417.cpp"
)
file(GLOB CIA430_TEST_SOURCES "${CMAKE_CURRENT_SOURCE_DIR}/profiles/cia430/*.cpp")

# FSoE unit tests, excluding the integration test that has its own executable
# (tether_fsoe_integration_tests) below.
file(GLOB_RECURSE FSOE_TEST_SOURCES "${CMAKE_CURRENT_SOURCE_DIR}/fsoe/*.cpp")
list(FILTER FSOE_TEST_SOURCES EXCLUDE REGEX ".*test_synapticon_safe_motion\\.cpp$")

# Create one test executable per library/module (only if sources exist).
# This replaces the former single monolithic "tether_tests" binary: each module
# now compiles and links independently, so a change in one area only rebuilds and
# relinks that module's test executable.
set(TETHER_FULL_TEST_LIBS
    tether_common
    tether_gcode
    tether_motion_control
    tether_motion_planner
    tether_controls
    tether_autotuning
    tether_identification
    tether_export
    tether_ethercat_common
    tether_ethercat_master
    tether_cia_profiles
    tether_device_drivers
    tether_fsoe
    tether_ethercat_slave
    tether_simulation
    tether_destabilizer
)

create_module_test(control_core "${CONTROL_CORE_SOURCES}" "${CONTROL_TEST_LIBS}" "")
create_module_test(control_extrusion "${CONTROL_EXTRUSION_SOURCES}" "${CONTROL_TEST_LIBS}" "")
create_module_test(control_composite "${CONTROL_COMPOSITE_SOURCES}" "${CONTROL_TEST_LIBS}" "")
create_module_test(control_robust "${CONTROL_ROBUST_SOURCES}" "${CONTROL_TEST_LIBS}" "")
create_module_test(control_qft "${CONTROL_QFT_SOURCES}" "${CONTROL_TEST_LIBS}" "")
create_module_test(control_thermal "${CONTROL_THERMAL_SOURCES}" "${CONTROL_TEST_LIBS}" "")
create_module_test(control_autotuning "${CONTROL_AUTOTUNING_SOURCES}" "${CONTROL_TEST_LIBS}" "")
if(CONTROL_AUTOTUNING_METHODS_SOURCES)
    create_module_test(control_autotuning_methods "${CONTROL_AUTOTUNING_METHODS_SOURCES}" "${CONTROL_TEST_LIBS}" "")
endif()

# Terminal UI helper + widget tests (headless ncurses via newterm)
if(TARGET tether_terminal_ui)
    set(TERMINAL_UI_TEST_SOURCES
        "${CMAKE_CURRENT_SOURCE_DIR}/terminal_ui/test_ansi_line.cpp"
        "${CMAKE_CURRENT_SOURCE_DIR}/terminal_ui/test_ncurses_widgets.cpp"
        "${CMAKE_CURRENT_SOURCE_DIR}/terminal_ui/test_ncurses_panels.cpp"
        "${CMAKE_CURRENT_SOURCE_DIR}/terminal_ui/test_ncurses_screens.cpp"
        "${CMAKE_CURRENT_SOURCE_DIR}/terminal_ui/test_ui_models.cpp"
    )
    create_module_test(terminal_ui "${TERMINAL_UI_TEST_SOURCES}"
                       "tether_common;tether_terminal_ui" "")
endif()

# Mesh tests (Delaunay triangulation, point location, interpolation,
# adaptive refinement, conservative bounds, serialization)
file(GLOB MESH_TEST_SOURCES CONFIGURE_DEPENDS
    "${CMAKE_CURRENT_SOURCE_DIR}/mesh/*.cpp"
)
if(MESH_TEST_SOURCES)
    create_module_test(mesh "${MESH_TEST_SOURCES}" "tether_common;tether_mesh" "")
endif()

# Analysis tests (G-code / motion path analysis)
set(ANALYSIS_TEST_SOURCES
    "${CMAKE_CURRENT_SOURCE_DIR}/analysis/test_analysis.cpp"
)
create_module_test(analysis "${ANALYSIS_TEST_SOURCES}" "tether_common;tether_analysis;tether_io_protocol" "")

# Beckhoff terminal driver tests (PdoChannelLayout, registries, chains,
# POS/DRV/PTO/PWM field offsets, FSoE exchange path)
file(GLOB BECKHOFF_TEST_SOURCES CONFIGURE_DEPENDS
    "${CMAKE_CURRENT_SOURCE_DIR}/beckhoff/*.cpp"
)
if(BECKHOFF_TEST_SOURCES)
    set(BECKHOFF_TEST_LIBS
        "tether_common;tether_ethercat_common;tether_ethercat_master;tether_device_drivers"
    )
    set(BECKHOFF_TEST_DEFS "")
    if(TARGET tether_fsoe)
        list(APPEND BECKHOFF_TEST_LIBS tether_fsoe)
        list(APPEND BECKHOFF_TEST_DEFS "TETHER_BECKHOFF_TEST_FSOE=1")
    endif()
    create_module_test(beckhoff "${BECKHOFF_TEST_SOURCES}"
                       "${BECKHOFF_TEST_LIBS}" "${BECKHOFF_TEST_DEFS}")
endif()

if(DC_TEST_SOURCES)
    create_module_test(dc
        "${DC_TEST_SOURCES}"
        "tether_common;tether_ethercat_common;tether_ethercat_master"
        ""
    )
endif()

if(DESTABILIZER_TEST_SOURCES)
    create_module_test(destabilizer
        "${DESTABILIZER_TEST_SOURCES}"
        "tether_common;tether_destabilizer"
        ""
    )
endif()

create_module_test(gcode_lexer_parser "${GCODE_LEXER_PARSER_SOURCES}" "tether_common;tether_gcode;tether_export" "")
create_module_test(gcode_interpolation "${GCODE_INTERPOLATION_SOURCES}" "tether_common;tether_gcode;tether_export" "")
create_module_test(gcode_types_variables "${GCODE_TYPES_VARIABLES_SOURCES}" "tether_common;tether_gcode;tether_export" "")
create_module_test(gcode_export "${GCODE_EXPORT_SOURCES}" "tether_common;tether_gcode;tether_export" "")

if(HAL_TEST_SOURCES)
    create_module_test(hal
        "${HAL_TEST_SOURCES}"
        "tether_common;tether_pcap;tether_hal;tether_ethercat_common;tether_ethercat_master"
        ""
    )
endif()

if(PCAP_TEST_SOURCES)
    create_module_test(pcap
        "${PCAP_TEST_SOURCES}"
        "tether_common;tether_pcap;tether_ethercat_common"
        ""
    )
endif()

if(TETHER_BUILD_AUTOMATION)
    file(GLOB AUTOMATION_TEST_SOURCES CONFIGURE_DEPENDS "${CMAKE_CURRENT_SOURCE_DIR}/automation/*.cpp")
    create_module_test(automation "${AUTOMATION_TEST_SOURCES}"
        "tether_common;tether_automation"
        "PNIO_GOLDEN_DIR=\"${CMAKE_CURRENT_SOURCE_DIR}/data-pnio-cm-golden\"")
endif()

if(TETHER_BUILD_IO_PROTOCOL)
    create_module_test(io_protocol "${IO_PROTOCOL_SOURCES}" "tether_common;tether_io_protocol" "")
    create_module_test_timeout(io_transport "${IO_TRANSPORT_SOURCES}" "tether_common;tether_io_protocol" "" 60)
    create_module_test(io_services "${IO_SERVICES_SOURCES}" "tether_common;tether_io_protocol" "")

    # tether_io_client dispatcher-level tests (IoSession + dispatch over an
    # in-proc pipe vs a real Session) — links the tool's logic library.
    if(TETHER_BUILD_IO_CLIENT)
        create_module_test(io_client
            "${CMAKE_CURRENT_SOURCE_DIR}/io/test_io_client_commands.cpp"
            "tether_common;tether_io_protocol;tether_io_client_lib" "")
        target_include_directories(tether_io_client_tests PRIVATE
            ${CMAKE_SOURCE_DIR}/tools/tether_io_client)
    endif()
    if(TETHER_BUILD_ETHERCAT_MASTER AND TETHER_BUILD_DEVICE_DRIVERS)
        create_module_test(io_exposers
            "${CMAKE_CURRENT_SOURCE_DIR}/io/test_io_as715n_exposer.cpp;${CMAKE_CURRENT_SOURCE_DIR}/io/test_io_named_sdo_exposer.cpp;${CMAKE_CURRENT_SOURCE_DIR}/io/test_io_snapshot_exposer.cpp"
            "tether_common;tether_io_protocol;tether_ethercat_master;tether_device_drivers" "")
    endif()
endif()

if(TETHER_BUILD_MODBUS)
    file(GLOB MODBUS_TEST_SOURCES "${CMAKE_CURRENT_SOURCE_DIR}/modbus/*.cpp")
    create_module_test(modbus "${MODBUS_TEST_SOURCES}"
        "tether_common;tether_modbus" "")
endif()

if(MOTION_TEST_SOURCES)
    create_module_test(motion
        "${MOTION_TEST_SOURCES}"
        "tether_common;tether_motion_control;tether_ethercat_common"
        ""
    )
endif()

create_module_test(motion_planner_curves "${MOTION_PLANNER_CURVES_SOURCES}" "${MOTION_PLANNER_LIBS}" "")
create_module_test(motion_planner_blend "${MOTION_PLANNER_BLEND_SOURCES}" "${MOTION_PLANNER_LIBS}" "")
# PH fast-path integration tests need a longer timeout (PH blend certification
# is expensive; the wide-envelope arc contract test alone takes ~120s).
create_module_test_timeout(motion_planner_integration "${MOTION_PLANNER_INTEGRATION_SOURCES}" "${MOTION_PLANNER_LIBS}" "" 300)
# Analytical extrusion compensation on WSS arcs (needs tether_controls for LUT/rheology).
create_module_test(motion_planner_analytical_extrusion "${MOTION_PLANNER_ANALYTICAL_EXTRUSION_SOURCES}" "${MOTION_PLANNER_ANALYTICAL_EXTRUSION_LIBS}" "")

# New geometry core (namespace tether::motion), Phase 1 of the motion-planner
# rewrite. Same wiring as create_module_test, plus a TEST_PREFIX so that
# `ctest -R motion_geometry` selects exactly this suite.
set(MOTION_GEOMETRY_SOURCES
    "${CMAKE_CURRENT_SOURCE_DIR}/motion_planner/geometry/VectorTests.cpp"
    "${CMAKE_CURRENT_SOURCE_DIR}/motion_planner/geometry/NurbsCurveTests.cpp"
    "${CMAKE_CURRENT_SOURCE_DIR}/motion_planner/geometry/BernsteinTests.cpp"
    "${CMAKE_CURRENT_SOURCE_DIR}/motion_planner/geometry/PointCurveDistanceTests.cpp"
    "${CMAKE_CURRENT_SOURCE_DIR}/motion_planner/geometry/PiecewiseNurbsPathTests.cpp"
    "${CMAKE_CURRENT_SOURCE_DIR}/motion_planner/geometry/CertifiedCurvatureSamplerTests.cpp"
    "${CMAKE_CURRENT_SOURCE_DIR}/motion_planner/geometry/PlanningSegmentConverterTests.cpp"
    "${CMAKE_CURRENT_SOURCE_DIR}/motion_planner/geometry/PathRecompressorTests.cpp"
    "${CMAKE_CURRENT_SOURCE_DIR}/motion_planner/geometry/SemanticBoundariesTests.cpp"
    "${CMAKE_CURRENT_SOURCE_DIR}/motion_planner/geometry/recompress/SpanPartitionerTests.cpp"
    "${CMAKE_CURRENT_SOURCE_DIR}/motion_planner/geometry/recompress/HausdorffCertifierTests.cpp"
    "${CMAKE_CURRENT_SOURCE_DIR}/motion_planner/geometry/recompress/LeastSquaresBSplineFitterTests.cpp"
    "${CMAKE_CURRENT_SOURCE_DIR}/motion_planner/geometry/recompress/CircularArcFitterTests.cpp"
    "${CMAKE_CURRENT_SOURCE_DIR}/motion_planner/geometry/recompress/SpanRefinerTests.cpp"
    "${CMAKE_CURRENT_SOURCE_DIR}/motion_planner/geometry/recompress/ParallelSpanExecutorTests.cpp"
    "${CMAKE_CURRENT_SOURCE_DIR}/motion_planner/geometry/recompress/RecompressionPipelineTests.cpp"
)
tether_add_test_executable(tether_motion_geometry_tests
    main.cpp
    ${MOTION_GEOMETRY_SOURCES}
)
target_include_directories(tether_motion_geometry_tests PRIVATE
    ${CMAKE_CURRENT_SOURCE_DIR}
    ${CMAKE_CURRENT_SOURCE_DIR}/mocks
    ${CMAKE_CURRENT_SOURCE_DIR}/mocks/esp
    ${CMAKE_CURRENT_SOURCE_DIR}/../include
    ${CMAKE_CURRENT_SOURCE_DIR}/../include/tether
    ${CMAKE_CURRENT_SOURCE_DIR}/../include/tether/export
    ${CMAKE_CURRENT_SOURCE_DIR}/../include/tether/livetune
    ${CMAKE_CURRENT_SOURCE_DIR}/../include/tether/motion_planner
    ${CMAKE_CURRENT_SOURCE_DIR}/../src
)
target_link_libraries(tether_motion_geometry_tests PRIVATE
    tether_common
    tether_motion_planner
    GTest::gtest
    GTest::gtest_main
    GTest::gmock
    GTest::gmock_main
)
target_compile_definitions(tether_motion_geometry_tests PRIVATE
    GCODE_STANDALONE_CAPI=1
    TETHER_ENABLE_ETHERCAT=1
    TETHER_COMPILE_MASTER=1
    TEST_PROJECT_ROOT=\"${CMAKE_SOURCE_DIR}\"
)
# 120 s: the fuzz tests (1e5-sample brute force) and the 1e6-piece laziness
# test exceed the default 30 s under Debug/ASAN.
gtest_discover_tests(tether_motion_geometry_tests
    TEST_PREFIX motion_geometry.
    PROPERTIES DISCOVERY_TIMEOUT ${TETHER_TEST_DISCOVERY_TIMEOUT} TIMEOUT ${TETHER_TEST_TIMEOUT_120}
)

# New blend layer (namespace tether::motion), Phase 2 of the motion-planner
# rewrite. `ctest -R motion_blend_new` selects exactly this suite.
set(MOTION_BLEND_NEW_SOURCES
    "${CMAKE_CURRENT_SOURCE_DIR}/motion_planner/blend/CornerAnalysisTests.cpp"
    "${CMAKE_CURRENT_SOURCE_DIR}/motion_planner/blend/BoundaryConditionsTests.cpp"
    "${CMAKE_CURRENT_SOURCE_DIR}/motion_planner/blend/BlendCurveBuilderTests.cpp"
    "${CMAKE_CURRENT_SOURCE_DIR}/motion_planner/blend/DeviationCertifierTests.cpp"
    "${CMAKE_CURRENT_SOURCE_DIR}/motion_planner/blend/PHQuinticBlendTests.cpp"
    "${CMAKE_CURRENT_SOURCE_DIR}/motion_planner/blend/ContinuityPropertyTests.cpp"
    "${CMAKE_CURRENT_SOURCE_DIR}/motion_planner/blend/BlendSolverTests.cpp"
    "${CMAKE_CURRENT_SOURCE_DIR}/motion_planner/blend/PathBlenderTests.cpp"
    "${CMAKE_CURRENT_SOURCE_DIR}/motion_planner/blend/ToleranceFuzzTests.cpp"
    "${CMAKE_CURRENT_SOURCE_DIR}/motion_planner/blend/SegmentConverterTests.cpp"
)
tether_add_test_executable(tether_motion_blend_new_tests
    main.cpp
    ${MOTION_BLEND_NEW_SOURCES}
)
target_include_directories(tether_motion_blend_new_tests PRIVATE
    ${CMAKE_CURRENT_SOURCE_DIR}
    ${CMAKE_CURRENT_SOURCE_DIR}/mocks
    ${CMAKE_CURRENT_SOURCE_DIR}/mocks/esp
    ${CMAKE_CURRENT_SOURCE_DIR}/../include
    ${CMAKE_CURRENT_SOURCE_DIR}/../include/tether
    ${CMAKE_CURRENT_SOURCE_DIR}/../include/tether/export
    ${CMAKE_CURRENT_SOURCE_DIR}/../include/tether/livetune
    ${CMAKE_CURRENT_SOURCE_DIR}/../include/tether/motion_planner
    ${CMAKE_CURRENT_SOURCE_DIR}/../src
)
target_link_libraries(tether_motion_blend_new_tests PRIVATE
    tether_common
    tether_motion_planner
    GTest::gtest
    GTest::gtest_main
    GTest::gmock
    GTest::gmock_main
)
target_compile_definitions(tether_motion_blend_new_tests PRIVATE
    GCODE_STANDALONE_CAPI=1
    TETHER_ENABLE_ETHERCAT=1
    TETHER_COMPILE_MASTER=1
    TEST_PROJECT_ROOT=\"${CMAKE_SOURCE_DIR}\"
)
gtest_discover_tests(tether_motion_blend_new_tests
    TEST_PREFIX motion_blend_new.
    PROPERTIES DISCOVERY_TIMEOUT ${TETHER_TEST_DISCOVERY_TIMEOUT} TIMEOUT ${TETHER_TEST_TIMEOUT_300}
)

# ReNURBS profile representation (namespace tether::motion::profile_renurbs).
# `ctest -R motion_renurbs` selects exactly this suite.
set(MOTION_RENURBS_SOURCES
    "${CMAKE_CURRENT_SOURCE_DIR}/motion_planner/profile_renurbs/test_ProfileSplineFitter.cpp"
    "${CMAKE_CURRENT_SOURCE_DIR}/motion_planner/profile_renurbs/test_ReNURBSProfileBuilder.cpp"
    "${CMAKE_CURRENT_SOURCE_DIR}/motion_planner/profile_renurbs/test_ProfileConstraintCertifier.cpp"
    "${CMAKE_CURRENT_SOURCE_DIR}/motion_planner/profile_renurbs/test_ReNURBSEdgeCases.cpp"
    "${CMAKE_CURRENT_SOURCE_DIR}/motion_planner/profile_renurbs/test_GenericReNURBS.cpp"
)
tether_add_test_executable(tether_motion_planner_renurbs_tests
    main.cpp
    ${MOTION_RENURBS_SOURCES}
)
target_include_directories(tether_motion_planner_renurbs_tests PRIVATE
    ${CMAKE_CURRENT_SOURCE_DIR}
    ${CMAKE_CURRENT_SOURCE_DIR}/mocks
    ${CMAKE_CURRENT_SOURCE_DIR}/mocks/esp
    ${CMAKE_CURRENT_SOURCE_DIR}/../include
    ${CMAKE_CURRENT_SOURCE_DIR}/../include/tether
    ${CMAKE_CURRENT_SOURCE_DIR}/../include/tether/export
    ${CMAKE_CURRENT_SOURCE_DIR}/../include/tether/livetune
    ${CMAKE_CURRENT_SOURCE_DIR}/../include/tether/motion_planner
    ${CMAKE_CURRENT_SOURCE_DIR}/../src
)
target_link_libraries(tether_motion_planner_renurbs_tests PRIVATE
    tether_common
    tether_motion_planner
    GTest::gtest
    GTest::gtest_main
    GTest::gmock
    GTest::gmock_main
)
target_compile_definitions(tether_motion_planner_renurbs_tests PRIVATE
    GCODE_STANDALONE_CAPI=1
    TETHER_ENABLE_ETHERCAT=1
    TETHER_COMPILE_MASTER=1
    TEST_PROJECT_ROOT=\"${CMAKE_SOURCE_DIR}\"
)
gtest_discover_tests(tether_motion_planner_renurbs_tests
    TEST_PREFIX motion_renurbs.
    PROPERTIES DISCOVERY_TIMEOUT ${TETHER_TEST_DISCOVERY_TIMEOUT} TIMEOUT ${TETHER_TEST_TIMEOUT_120}
)

create_module_test(livetune_core "${LIVETUNE_CORE_SOURCES}" "${LIVETUNE_LIBS}" "")
create_module_test(livetune_machine "${LIVETUNE_MACHINE_SOURCES}" "${LIVETUNE_LIBS}" "")
create_module_test(livetune_identification "${LIVETUNE_IDENTIFICATION_SOURCES}" "${LIVETUNE_LIBS}" "")

# Servo Magician: executor state machine + run persistence
if(TARGET tether_servo)
    set(SERVO_SOURCES
        "${CMAKE_CURRENT_SOURCE_DIR}/servo/test_servo_executor.cpp"
        "${CMAKE_CURRENT_SOURCE_DIR}/servo/test_servo_runstore.cpp"
        "${CMAKE_CURRENT_SOURCE_DIR}/servo/test_servo_soak.cpp"
        "${CMAKE_CURRENT_SOURCE_DIR}/io/test_io_servo_service.cpp"
    )
    create_module_test(servo "${SERVO_SOURCES}"
        "tether_common;tether_motion_control;tether_motion_planner;tether_servo"
        "")
endif()

if(CIA301_TEST_SOURCES)
    create_module_test(profiles_cia301
        "${CIA301_TEST_SOURCES}"
        "tether_common;tether_ethercat_common;tether_ethercat_master;tether_cia_profiles"
        ""
    )
endif()

if(CIA401_TEST_SOURCES)
    create_module_test(profiles_cia401
        "${CIA401_TEST_SOURCES}"
        "tether_common;tether_ethercat_common;tether_ethercat_slave;tether_ethercat_master;tether_cia_profiles"
        ""
    )
endif()

create_module_test(profiles_cia402_state "${CIA402_STATE_SOURCES}" "${CIA402_PROFILE_LIBS}" "")
create_module_test(profiles_cia402_homing "${CIA402_HOMING_SOURCES}" "${CIA402_PROFILE_LIBS}" "")
create_module_test(profiles_cia402_motion "${CIA402_MOTION_SOURCES}" "${CIA402_PROFILE_LIBS}" "")
create_module_test(profiles_cia402_motor "${CIA402_MOTOR_SOURCES}" "${CIA402_PROFILE_LIBS}" "")
create_module_test(profiles_cia402_coverage "${CIA402_COVERAGE_SOURCES}" "${CIA402_PROFILE_LIBS}" "")

if(CIA404_TEST_SOURCES)
    create_module_test(profiles_cia404
        "${CIA404_TEST_SOURCES}"
        "tether_common;tether_ethercat_common;tether_ethercat_slave;tether_ethercat_master;tether_cia_profiles"
        ""
    )
endif()

if(CIA405_TEST_SOURCES)
    create_module_test(profiles_cia405
        "${CIA405_TEST_SOURCES}"
        "tether_common;tether_ethercat_common;tether_ethercat_slave;tether_ethercat_master;tether_cia_profiles"
        ""
    )
endif()

if(CIA406_TEST_SOURCES)
    create_module_test(profiles_cia406
        "${CIA406_TEST_SOURCES}"
        "tether_common;tether_ethercat_common;tether_ethercat_slave;tether_ethercat_master;tether_cia_profiles"
        ""
    )
endif()

if(CIA408_TEST_SOURCES)
    create_module_test(profiles_cia408
        "${CIA408_TEST_SOURCES}"
        "tether_common;tether_ethercat_common;tether_ethercat_slave;tether_ethercat_master;tether_cia_profiles"
        ""
    )
endif()

if(CIA410_TEST_SOURCES)
    create_module_test(profiles_cia410
        "${CIA410_TEST_SOURCES}"
        "tether_common;tether_ethercat_common;tether_ethercat_slave;tether_ethercat_master;tether_cia_profiles"
        ""
    )
endif()

if(CIA417_TEST_SOURCES)
    create_module_test(profiles_cia417
        "${CIA417_TEST_SOURCES}"
        "tether_common;tether_ethercat_common;tether_ethercat_slave;tether_ethercat_master;tether_cia_profiles"
        ""
    )
endif()

if(CIA430_TEST_SOURCES)
    create_module_test(profiles_cia430
        "${CIA430_TEST_SOURCES}"
        "tether_common;tether_ethercat_common;tether_ethercat_slave;tether_ethercat_master;tether_cia_profiles"
        ""
    )
endif()

create_module_test(simulation_systems "${SIMULATION_SYSTEMS_SOURCES}" "tether_common;tether_simulation" "")
# The simulation_engine module includes AllSystemsStayNonzeroThroughHalfSecondWithNonzeroInitialCondition
# which runs 70 dynamical systems × 100 RK4 steps each. Under TSAN/ASAN the per-step
# overhead is 5-10×, and with --parallel $(nproc) on a 4-core CI runner the
# wall-clock time can exceed the default 30 s timeout.
create_module_test_timeout(simulation_engine "${SIMULATION_ENGINE_SOURCES}" "tether_common;tether_simulation" "" 120)

if(SLAVE_TEST_SOURCES)
    create_module_test(slave
        "${SLAVE_TEST_SOURCES}"
        "tether_common;tether_ethercat_common;tether_ethercat_slave"
        ""
    )
endif()

if(SII_TEST_SOURCES)
    create_module_test(sii
        "${SII_TEST_SOURCES};${CMAKE_CURRENT_SOURCE_DIR}/sii/mocks_private/raw_transport_test_stubs.cpp"
        "tether_common;tether_ethercat_common;tether_ethercat_master"
        ""
    )
endif()

# The ESI parser tests load XML fixtures from hardcoded absolute paths that only
# exist on the original author's machine, so they are not part of the default
# suite (they were never in the old monolithic binary). They are only built when
# TETHER_BUILD_MODULE_TESTS is enabled (e.g. by the ASAN/TSAN CI jobs).
# They also require the tether_esi library, which is only created when
# TETHER_BUILD_EXTRACT_ESI is ON, so guard on the target being present.
if(TETHER_BUILD_MODULE_TESTS AND ESI_TEST_SOURCES AND TARGET tether_esi)
    create_module_test(esi
        "${ESI_TEST_SOURCES}"
        "tether_common;tether_esi"
        ""
    )
endif()

if(MAILBOX_TEST_SOURCES)
    create_module_test(mailbox
        "${MAILBOX_TEST_SOURCES}"
        "tether_common;tether_ethercat_common;tether_ethercat_master;tether_ethercat_slave;tether_cia_profiles"
        ""
    )
endif()

create_module_test(slave_emulation_core "${SLAVE_EMULATION_CORE_SOURCES}" "${SLAVE_EMULATION_LIBS}" "")
create_module_test(slave_emulation_etg5000 "${SLAVE_EMULATION_ETG5000_SOURCES}" "${SLAVE_EMULATION_LIBS}" "")
create_module_test(slave_emulation_profiles "${SLAVE_EMULATION_PROFILES_SOURCES}" "${SLAVE_EMULATION_LIBS}" "")

if(EXPORT_TEST_SOURCES)
    create_module_test(export
        "${EXPORT_TEST_SOURCES}"
        "tether_common;tether_motion_planner;tether_export"
        ""
    )
endif()

if(LIVETUNE_TEST_SOURCES)
    create_module_test(livetune
        "${LIVETUNE_TEST_SOURCES}"
        "${LIVETUNE_LIBS}"
        ""
    )
endif()

if(FSOE_TEST_SOURCES)
    create_module_test(fsoe
        "${FSOE_TEST_SOURCES}"
        "tether_common;tether_hal;tether_controls;tether_motion_control;tether_ethercat_common;tether_ethercat_master;tether_cia_profiles;tether_fsoe"
        ""
    )
endif()

if(PLATFORM_TEST_SOURCES)
    create_module_test(platform
        "${PLATFORM_TEST_SOURCES}"
        "tether_common;tether_hal"
        ""
    )
endif()

# Timing-sensitive platform tests — RUN_SERIAL so ctest never runs them
# concurrently with other suites (deadline assertions flake under -jN load).
tether_add_test_executable(tether_platform_serial_tests
    platform/test_deadline_timer.cpp
)

target_include_directories(tether_platform_serial_tests PRIVATE
    ${CMAKE_CURRENT_SOURCE_DIR}
    ${CMAKE_CURRENT_SOURCE_DIR}/../include
    ${CMAKE_CURRENT_SOURCE_DIR}/../include/tether
    ${CMAKE_CURRENT_SOURCE_DIR}/../src
)

target_link_libraries(tether_platform_serial_tests
    tether_common
    tether_hal
    GTest::gtest_main
    GTest::gmock
)

target_compile_definitions(tether_platform_serial_tests PRIVATE
    TETHER_ENABLE_ETHERCAT=1
    TETHER_COMPILE_MASTER=1
)

gtest_discover_tests(tether_platform_serial_tests
    PROPERTIES DISCOVERY_TIMEOUT ${TETHER_TEST_DISCOVERY_TIMEOUT} TIMEOUT ${TETHER_TEST_TIMEOUT_60} RUN_SERIAL TRUE)

if(MOCKS_TEST_SOURCES)
    create_module_test(mocks
        "${MOCKS_TEST_SOURCES}"
        "${TETHER_FULL_TEST_LIBS}"
        ""
    )
endif()

tether_add_test_executable(tether_fsoe_integration_tests
    fsoe/test_synapticon_safe_motion.cpp
)

target_include_directories(tether_fsoe_integration_tests PRIVATE
    ${CMAKE_CURRENT_SOURCE_DIR}
    ${CMAKE_CURRENT_SOURCE_DIR}/../include
    ${CMAKE_CURRENT_SOURCE_DIR}/../include/tether
    ${CMAKE_CURRENT_SOURCE_DIR}/../src
)

target_link_libraries(tether_fsoe_integration_tests
    tether_common
    tether_hal
    tether_controls
    tether_motion_control
    tether_ethercat_common
    tether_ethercat_master
    tether_cia_profiles
    tether_fsoe
    GTest::gtest
    GTest::gtest_main
)

target_compile_definitions(tether_fsoe_integration_tests PRIVATE
    TETHER_ENABLE_ETHERCAT=1
    TETHER_COMPILE_MASTER=1
)

gtest_discover_tests(tether_fsoe_integration_tests PROPERTIES DISCOVERY_TIMEOUT ${TETHER_TEST_DISCOVERY_TIMEOUT} TIMEOUT ${TETHER_TEST_TIMEOUT_30})

tether_add_test_executable(tether_header_tests
    sii/zero_coverage_header_tests.cpp
    sii/zero_coverage_headers_more.cpp
)

target_include_directories(tether_header_tests PRIVATE
    ${CMAKE_CURRENT_SOURCE_DIR}
    ${CMAKE_CURRENT_SOURCE_DIR}/../include
    ${CMAKE_CURRENT_SOURCE_DIR}/../include/tether
    ${CMAKE_CURRENT_SOURCE_DIR}/../src
)

target_link_libraries(tether_header_tests
    GTest::gtest_main
)

target_compile_definitions(tether_header_tests PRIVATE
)

gtest_discover_tests(tether_header_tests PROPERTIES DISCOVERY_TIMEOUT ${TETHER_TEST_DISCOVERY_TIMEOUT} TIMEOUT ${TETHER_TEST_TIMEOUT_30})

# Utility tests (header-only utilities, no EtherCAT dependencies)
tether_add_test_executable(tether_utils_tests
    utils/test_spsc_ring.cpp
    utils/test_spsc_byte_ring.cpp
    common/test_pending_slot.cpp
    common/test_stage_timer.cpp
    common/test_window_stats.cpp
    common/test_motion_profile.cpp
    common/test_dedup_logger.cpp
)

target_include_directories(tether_utils_tests PRIVATE
    ${CMAKE_CURRENT_SOURCE_DIR}
    ${CMAKE_CURRENT_SOURCE_DIR}/../include
    ${CMAKE_CURRENT_SOURCE_DIR}/../include/tether
)

target_link_libraries(tether_utils_tests
    tether_common
    GTest::gtest_main
)

gtest_discover_tests(tether_utils_tests PROPERTIES DISCOVERY_TIMEOUT ${TETHER_TEST_DISCOVERY_TIMEOUT} TIMEOUT ${TETHER_TEST_TIMEOUT_30})

# Helper to create ethercat test executables with common settings
function(create_ethercat_test NAME)
    cmake_parse_arguments(ET "" "" "SOURCES;LIBS;DEFS" ${ARGN})
    tether_add_test_executable(tether_ethercat_${NAME}_tests
        ${ET_SOURCES}
    )
    target_include_directories(tether_ethercat_${NAME}_tests PRIVATE
        ${CMAKE_CURRENT_SOURCE_DIR}
        ${CMAKE_CURRENT_SOURCE_DIR}/../include
        ${CMAKE_CURRENT_SOURCE_DIR}/../include/tether
        ${CMAKE_CURRENT_SOURCE_DIR}/../src
        ${CMAKE_CURRENT_SOURCE_DIR}/../src/ethercat
    )
    target_link_libraries(tether_ethercat_${NAME}_tests
        tether_ethercat_common
        ${ET_LIBS}
        GTest::gtest_main
        GTest::gmock
    )
    target_compile_definitions(tether_ethercat_${NAME}_tests PRIVATE
        ${ET_DEFS}
    )
    gtest_discover_tests(tether_ethercat_${NAME}_tests PROPERTIES DISCOVERY_TIMEOUT ${TETHER_TEST_DISCOVERY_TIMEOUT} TIMEOUT ${TETHER_TEST_TIMEOUT_30})
endfunction()

# Common stubs and source files compiled into each ethercat test exe
set(ETHERCAT_COMMON_STUBS
    mocks/ethercat_platform_stubs.cpp
    sii/mocks_private/eeprom_test_stubs.cpp
)
set(ETHERCAT_COMMON_SRC
    ../src/ethercat/SlaveEmulator.cpp
    ../src/ethercat/SlaveEmulator_CiA402.cpp
    ../src/ethercat/SlaveEmulator_Network.cpp
    ../src/ethercat/raw/FoE.cpp
    ../src/ethercat/FaultDetection.cpp
    ../src/ethercat/WriteVerify.cpp
    ../src/ethercat/CoEManager.cpp
    ../src/ethercat/raw/CoEPendingFutures.cpp
    ../src/ethercat/raw/CoEManager_retry.cpp
    ../src/ethercat/raw/CoEManager_worker.cpp
    ../src/ethercat/raw/CoEErrorStrings.cpp
    ../src/ethercat/raw/CoEEntryTransactions.cpp
    ../src/ethercat/raw/SDOErrorDecoder.cpp
    ../src/ethercat/raw/PDOManager.cpp
    ../src/ethercat/raw/PDOManager_smconfig.cpp
    ../src/ethercat/raw/PDOManager_mapping.cpp
    ../src/ethercat/raw/PDOManager_transfer.cpp
    ../src/ethercat/raw/PDOManager_queue.cpp
    ../src/ethercat/raw/PDOManager_bulk.cpp
    ../src/ethercat/raw/PDOManager_cyclic.cpp
    ../src/ethercat/raw/PDOManager_exchange.cpp
    ../src/ethercat/raw/PDOMapping.cpp
    ../src/ethercat/raw/PDOKeepAlive.cpp
    ../src/ethercat/raw/LogicalAddressManager.cpp
    ../src/ethercat/raw/LogicalAddressManager_cyclic.cpp
    ../src/ethercat/raw/LogicalAddressManager_polled.cpp
    ../src/ethercat/raw/TxFailureDiagnostics.cpp
    ../src/ethercat/raw/LogicalAddressManager_slices.cpp
    ../src/ethercat/raw/LogicalAddressManager_health.cpp
    ../src/ethercat/ProcessImage.cpp
    ../src/ethercat/ProcessImage_shm.cpp
    ../src/ethercat/DCClass.cpp
    ../src/ethercat/RealtimeLoop.cpp
    ../src/ethercat/RealtimeJitterMonitor.cpp
    ../src/ethercat/ConditionalPacketRouter.cpp
    ../src/ethercat/TransactionRouter.cpp
    ../src/ethercat/Retry.cpp
    ../src/fmmu/FMMUConfiguration.cpp
)

# PDO/FMMU tests
create_ethercat_test(pdo
    SOURCES
        ethercat/test_pdo_manager.cpp
        ethercat/test_pdo_modes.cpp
        ethercat/test_logical_address_manager.cpp
        ethercat/test_lrw_selfheal.cpp
        ethercat/test_fmmu_manager.cpp
        ethercat/test_pdo_api.cpp
        ethercat/test_pdo_to_string.cpp
        ethercat/test_pdo_utils.cpp
        ethercat/test_sync_manager_validation.cpp
        ethercat/test_custom_pdo_mapping.cpp
        ethercat/test_multi_pdo_mapping.cpp
        ethercat/test_synapticon_pdo_mapping.cpp
        ethercat/test_process_image.cpp
        ${ETHERCAT_COMMON_STUBS}
        ../src/ethercat/raw/PDOManager.cpp
        ../src/ethercat/raw/PDOManager_smconfig.cpp
        ../src/ethercat/raw/PDOManager_mapping.cpp
        ../src/ethercat/raw/PDOManager_transfer.cpp
        ../src/ethercat/raw/PDOManager_queue.cpp
        ../src/ethercat/raw/PDOManager_bulk.cpp
        ../src/ethercat/raw/PDOManager_cyclic.cpp
        ../src/ethercat/raw/PDOManager_exchange.cpp
        ../src/ethercat/raw/PDOMapping.cpp
        ../src/ethercat/raw/PDOKeepAlive.cpp
        ../src/ethercat/raw/LogicalAddressManager.cpp
        ../src/ethercat/raw/LogicalAddressManager_cyclic.cpp
        ../src/ethercat/raw/LogicalAddressManager_polled.cpp
        ../src/ethercat/raw/LogicalAddressManager_slices.cpp
        ../src/ethercat/raw/LogicalAddressManager_health.cpp
        ../src/ethercat/raw/TxFailureDiagnostics.cpp
        ../src/ethercat/ProcessImage.cpp
        ../src/ethercat/ProcessImage_shm.cpp
        ../src/ethercat/CoEManager.cpp
        ../src/ethercat/raw/CoEPendingFutures.cpp
        ../src/ethercat/raw/CoEManager_retry.cpp
        ../src/ethercat/raw/CoEManager_worker.cpp
        ../src/ethercat/raw/CoEErrorStrings.cpp
        ../src/ethercat/raw/CoEEntryTransactions.cpp
        ../src/ethercat/raw/SDOErrorDecoder.cpp
        ../src/ethercat/FaultDetection.cpp
        ../src/ethercat/DebugGate.cpp
        ../src/ethercat/DebugConditions.cpp
        ../src/ethercat/utils/PDO.cpp
        ../src/ethercat/SyncManagerValidation.cpp
        ../src/fmmu/FMMUConfiguration.cpp
)

# Protocol tests (FoE, SDO, fault detection, write-verify, retry)
create_ethercat_test(protocol
    SOURCES
        sii/foe_tests.cpp
        sii/fault_detection_tests.cpp
        sii/slave_emulator_tests.cpp
        ethercat/test_fault_detection.cpp
        ethercat/test_fault_detector_coverage.cpp
        ethercat/test_fault_names_coverage.cpp
        ethercat/test_write_verify.cpp
        ethercat/test_sdo_async.cpp
        ethercat/test_foe.cpp
        ethercat/test_retry_global.cpp
        ethercat/test_ethercat_retry.cpp
        ethercat/test_ethercat_retry_smoke.cpp
        ethercat/test_host_stubs.cpp
        ethercat/test_slave_status_poller.cpp
        ${ETHERCAT_COMMON_STUBS}
        ../src/ethercat/SlaveEmulator.cpp
        ../src/ethercat/SlaveEmulator_CiA402.cpp
        ../src/ethercat/SlaveEmulator_Network.cpp
        ../src/ethercat/raw/FoE.cpp
        ../src/ethercat/FaultDetection.cpp
        ../src/ethercat/SlaveStatusPoller.cpp
        ../src/ethercat/WriteVerify.cpp
        ../src/ethercat/CoEManager.cpp
        ../src/ethercat/raw/CoEPendingFutures.cpp
        ../src/ethercat/raw/CoEManager_retry.cpp
        ../src/ethercat/raw/CoEManager_worker.cpp
        ../src/ethercat/raw/CoEErrorStrings.cpp
        ../src/ethercat/raw/CoEEntryTransactions.cpp
        ../src/ethercat/raw/SDOErrorDecoder.cpp
        ../src/ethercat/raw/PDOManager.cpp
        ../src/ethercat/raw/PDOManager_smconfig.cpp
        ../src/ethercat/raw/PDOManager_mapping.cpp
        ../src/ethercat/raw/PDOManager_transfer.cpp
        ../src/ethercat/raw/PDOManager_queue.cpp
        ../src/ethercat/raw/PDOManager_bulk.cpp
        ../src/ethercat/raw/PDOManager_cyclic.cpp
        ../src/ethercat/raw/PDOManager_exchange.cpp
        ../src/ethercat/raw/PDOMapping.cpp
        ../src/ethercat/raw/PDOKeepAlive.cpp
        ../src/ethercat/raw/LogicalAddressManager.cpp
        ../src/ethercat/raw/LogicalAddressManager_cyclic.cpp
        ../src/ethercat/raw/LogicalAddressManager_polled.cpp
        ../src/ethercat/raw/LogicalAddressManager_slices.cpp
        ../src/ethercat/raw/LogicalAddressManager_health.cpp
        ../src/ethercat/raw/TxFailureDiagnostics.cpp
        ../src/ethercat/ProcessImage.cpp
        ../src/ethercat/ProcessImage_shm.cpp
        ../src/ethercat/DebugGate.cpp
        ../src/ethercat/DebugConditions.cpp
        ../src/ethercat/Retry.cpp
        ../src/ethercat/host_stubs.cpp
        ../src/ethercat/ConditionalPacketRouter.cpp
        ../src/ethercat/TransactionRouter.cpp
)

# Timing tests (DC, realtime loop, jitter)
create_ethercat_test(timing
    SOURCES
        ethercat/test_dc.cpp
        ethercat/test_realtime_loop.cpp
        ethercat/test_jitter_monitor.cpp
        ethercat/test_dc_configuration_validation.cpp
        ethercat/test_dc_consistency_coverage.cpp
        ${ETHERCAT_COMMON_STUBS}
        ../src/ethercat/DCClass.cpp
        ../src/ethercat/RealtimeLoop.cpp
        ../src/ethercat/RealtimeJitterMonitor.cpp
    LIBS tether_ethercat_master
    DEFS TETHER_COMPILE_MASTER=1
)

# Master/coverage tests (vlan router, master frame, sync manager)
create_ethercat_test(coverage
    SOURCES
        ethercat/test_vlan_router.cpp
        ethercat/test_master_frame_coverage.cpp
        ethercat/test_master_udp_encapsulation.cpp
        ethercat/test_sync_manager.cpp
        ethercat/test_set_preop_fault_diagnose.cpp
        ethercat/test_set_preop_retry.cpp
        ethercat/test_mailbox_utils.cpp
        ethercat/test_voe_eoe.cpp
        ethercat/test_dc_manager_coverage.cpp
        ethercat/test_dc_utils.cpp
        ethercat/test_sdo_polling.cpp
        ethercat/test_cia402_emulator.cpp
        ethercat/test_slave_groups.cpp
        ethercat/test_encapsulation.cpp
        ethercat/test_esc211_coverage.cpp
        ethercat/test_esc211_managers.cpp
        ethercat/test_rsap_information_processor.cpp
        ethercat/test_rp20_device.cpp
        ethercat/test_drives_misc.cpp
        ethercat/test_reset_controller.cpp
        ethercat/test_EtherCATResetController_coverage.cpp
        ethercat/test_debug_gate_coverage.cpp
        ethercat/test_diagnostics_internals_coverage.cpp
        ethercat/test_mailbox_endpoint_config.cpp
        ethercat/test_sdo_abort_report.cpp
        ethercat/test_motion_loops.cpp
        ethercat/test_pdo_region_manager.cpp
        ethercat/test_discovery_state_coverage.cpp
        ethercat/test_cia402_op_transition.cpp
        ethercat/test_cbpf_interpreter.cpp
        ethercat/test_foe_manager.cpp
        ethercat/test_host_setup.cpp
        ethercat/test_slave_mailbox_coverage.cpp
        ethercat/test_slave_sdo_coverage.cpp
        ethercat/test_safety_diagnostics.cpp
        ethercat/test_sdo_transaction_base.cpp
        ethercat/test_slave_state_coverage.cpp
        ethercat/test_misc_state_utils.cpp
        ethercat/test_core_utils_coverage.cpp
        ethercat/test_coe_pending_futures.cpp
        ethercat/test_pdo_utils.cpp
        ethercat/test_sdo_command_channel.cpp
        ethercat/test_drive_state_cov.cpp
        ethercat/test_pdo_manager_transfer.cpp
        ethercat/test_pdo_smconfig.cpp
        ethercat/test_master_transports.cpp
        ethercat/test_coe_entry_transactions.cpp
        ethercat/test_debug_gate.cpp
        ethercat/test_ecat_misc_utils.cpp
        ethercat/test_tx_failure_diag.cpp
        ethercat/test_network_emulator.cpp
        ethercat/test_process_image.cpp
        ethercat/test_pdo_queue_keepalive.cpp
        ethercat/test_lam_cov.cpp
        ethercat/test_sdo_segmented_wire.cpp
        ethercat/test_slave_pdo_custom_wire.cpp
        ethercat/test_slave_state_wire.cpp
        ethercat/test_slavegroup_mailbox_cov.cpp
        ethercat/test_encapsulation_setup.cpp
        ethercat/test_host_setup_wire.cpp
        ethercat/test_syncmanager_cov.cpp
        ethercat/test_diagnostics_slave_cov.cpp
        ethercat/test_discovery_parallel.cpp
        ethercat/test_slave_status_poller.cpp
        ethercat/test_master_sii_coverage.cpp
        ethercat/test_slavegroup_coe_coverage.cpp
        ethercat/test_mailbox_recovery.cpp
        ethercat/test_slave_pdo_registration.cpp
        ethercat/test_packet_debugger.cpp
        ethercat/test_cyclic_task_scheduler.cpp
        ethercat/test_sync_diagnostics.cpp
        ethercat/test_write_verify.cpp
        ethercat/test_ethercat_panels_coverage.cpp
        ${ETHERCAT_COMMON_STUBS}
        ../src/ethercat/SlaveEmulator.cpp
        ../src/ethercat/SlaveEmulator_CiA402.cpp
        ../src/ethercat/SlaveEmulator_Network.cpp
        ../src/ethercat/ConditionalPacketRouter.cpp
        ../src/ethercat/TransactionRouter.cpp
        ../src/ethercat/SdoCommandChannel.cpp
    LIBS tether_ethercat_master;tether_cia_profiles;tether_device_drivers
    DEFS TETHER_COMPILE_MASTER=1
)

# EtherCAT integration tests (master ↔ slave communication via paired
# loopback interfaces).  Separated from unit tests because they exercise
# full end-to-end communication paths and may require more time/resources.
tether_add_test_executable(tether_ethercat_integration_tests
    ethercat/test_integration_paired.cpp
    ${ETHERCAT_COMMON_STUBS}
    ../src/ethercat/SlaveEmulator.cpp
    ../src/ethercat/SlaveEmulator_CiA402.cpp
    ../src/ethercat/SlaveEmulator_Network.cpp
    ../src/ethercat/ConditionalPacketRouter.cpp
    ../src/ethercat/TransactionRouter.cpp
)

target_include_directories(tether_ethercat_integration_tests PRIVATE
    ${CMAKE_CURRENT_SOURCE_DIR}
    ${CMAKE_CURRENT_SOURCE_DIR}/../include
    ${CMAKE_CURRENT_SOURCE_DIR}/../include/tether
    ${CMAKE_CURRENT_SOURCE_DIR}/../src
)

target_link_libraries(tether_ethercat_integration_tests
    tether_ethercat_common
    tether_ethercat_master
    GTest::gtest_main
    GTest::gmock
)

target_compile_definitions(tether_ethercat_integration_tests PRIVATE
    TETHER_COMPILE_MASTER=1
)

gtest_discover_tests(tether_ethercat_integration_tests PROPERTIES DISCOVERY_TIMEOUT ${TETHER_TEST_DISCOVERY_TIMEOUT} TIMEOUT ${TETHER_TEST_TIMEOUT_30})

# EtherCAT master + slave state-machine tests (needs full Master/Slave linkage)
tether_add_test_executable(tether_ethercat_master_tests
    ethercat/test_ethercat_slave.cpp
    ethercat/test_slave_names.cpp
    ethercat/test_slave_discovery_manager.cpp
    ethercat/test_transaction_router_waitany.cpp
    ethercat/test_transaction_router_purge.cpp
    ethercat/test_lrw_stale_echo.cpp
    ethercat/test_cyclic_channel.cpp
    ethercat/test_cyclic_executive.cpp
    ethercat/test_async_loop.cpp
    ethercat/test_cbpf_program_factory.cpp
    ethercat/test_proxy_forwarder.cpp
    ethercat/test_proxy_integration.cpp
    ethercat/test_vlan_probe.cpp
)

target_include_directories(tether_ethercat_master_tests PRIVATE
    ${CMAKE_CURRENT_SOURCE_DIR}
    ${CMAKE_CURRENT_SOURCE_DIR}/../include
    ${CMAKE_CURRENT_SOURCE_DIR}/../include/tether
    ${CMAKE_CURRENT_SOURCE_DIR}/../src
)

target_link_libraries(tether_ethercat_master_tests
    tether_ethercat_common
    tether_ethercat_master
    GTest::gtest_main
    GTest::gmock
)

target_compile_definitions(tether_ethercat_master_tests PRIVATE
    TETHER_COMPILE_MASTER=1
)

gtest_discover_tests(tether_ethercat_master_tests PROPERTIES DISCOVERY_TIMEOUT ${TETHER_TEST_DISCOVERY_TIMEOUT} TIMEOUT ${TETHER_TEST_TIMEOUT_30})

# Emulated Beckhoff fleet <-> master over the UDP-carried Ethernet-frame
# transport (examples/common headers; needs both master and slave libs).
if(TARGET tether_ethercat_slave)
tether_add_test_executable(tether_ethercat_beckhoff_fleet_tests
    ethercat/test_beckhoff_fleet.cpp
    ethercat/test_beckhoff_esi_catalog.cpp
)

target_include_directories(tether_ethercat_beckhoff_fleet_tests PRIVATE
    ${CMAKE_CURRENT_SOURCE_DIR}
    ${CMAKE_CURRENT_SOURCE_DIR}/../include
    ${CMAKE_CURRENT_SOURCE_DIR}/../include/tether
    ${CMAKE_CURRENT_SOURCE_DIR}/../src
    ${CMAKE_SOURCE_DIR}/examples
)

target_link_libraries(tether_ethercat_beckhoff_fleet_tests
    tether_ethercat_common
    tether_ethercat_master
    tether_ethercat_slave
    tether_hal
    tether_common
    GTest::gtest_main
    GTest::gmock
)

target_compile_definitions(tether_ethercat_beckhoff_fleet_tests PRIVATE
    TETHER_COMPILE_MASTER=1
)

gtest_discover_tests(tether_ethercat_beckhoff_fleet_tests PROPERTIES DISCOVERY_TIMEOUT ${TETHER_TEST_DISCOVERY_TIMEOUT} TIMEOUT ${TETHER_TEST_TIMEOUT_60})
endif()

# Privileged realtime integration tests — exercise AF_PACKET / PACKET_MMAP
# rings / kernel cBPF demux / SCHED_FIFO / SCHED_DEADLINE / CPU isolation /
# mlock.  Every test auto-skips without the needed capability, so the binary
# is a clean no-op unprivileged.  Run it with the caps `runec` grants
# (CAP_NET_RAW + CAP_NET_ADMIN + CAP_SYS_NICE):
#     runec ./bin/tests/tether_ethercat_rt_privileged_tests
# cgroup cpuset/IRQ-affinity writes instead need runec-cpuisolate
# (CAP_DAC_OVERRIDE) or root.  For the privilege-separated mode use:
#     runec-cpuisolate ./bin/tether-cpuisolate-wrapper -- \
#         ./bin/tests/tether_ethercat_rt_privileged_tests
# See docs/ReducingCyclicJitter.md.
tether_add_test_executable(tether_ethercat_rt_privileged_tests
    ethercat/test_rt_privileged.cpp
)

target_include_directories(tether_ethercat_rt_privileged_tests PRIVATE
    ${CMAKE_CURRENT_SOURCE_DIR}
    ${CMAKE_CURRENT_SOURCE_DIR}/../include
    ${CMAKE_CURRENT_SOURCE_DIR}/../include/tether
    ${CMAKE_CURRENT_SOURCE_DIR}/../src
)

target_link_libraries(tether_ethercat_rt_privileged_tests
    tether_ethercat_common
    tether_ethercat_master
    GTest::gtest_main
    GTest::gmock
)

# HAL-level end-to-end coverage (LinuxEthernet::poll → kernel cBPF →
# VLANRouter) is compiled in only when the HAL component exists.
if(TARGET tether_hal)
    target_link_libraries(tether_ethercat_rt_privileged_tests tether_hal)
    target_compile_definitions(tether_ethercat_rt_privileged_tests PRIVATE
        TETHER_TEST_HAVE_HAL=1)
endif()

target_compile_definitions(tether_ethercat_rt_privileged_tests PRIVATE
    TETHER_COMPILE_MASTER=1
)

gtest_discover_tests(tether_ethercat_rt_privileged_tests PROPERTIES DISCOVERY_TIMEOUT ${TETHER_TEST_DISCOVERY_TIMEOUT} TIMEOUT ${TETHER_TEST_TIMEOUT_60})

# EtherCAT slave supervisor tests (needs full Master linkage for ALResetController,
# SlaveStatusPoller, and Slave access)
tether_add_test_executable(tether_ethercat_supervisor_tests
    ethercat/test_slave_supervisor.cpp
)

target_include_directories(tether_ethercat_supervisor_tests PRIVATE
    ${CMAKE_CURRENT_SOURCE_DIR}
    ${CMAKE_CURRENT_SOURCE_DIR}/../include
    ${CMAKE_CURRENT_SOURCE_DIR}/../include/tether
    ${CMAKE_CURRENT_SOURCE_DIR}/../src
    ${CMAKE_CURRENT_SOURCE_DIR}/../src/ethercat
)

target_link_libraries(tether_ethercat_supervisor_tests
    tether_ethercat_common
    tether_ethercat_master
    GTest::gtest_main
    GTest::gmock
)

target_compile_definitions(tether_ethercat_supervisor_tests PRIVATE
    TETHER_COMPILE_MASTER=1
)

gtest_discover_tests(tether_ethercat_supervisor_tests PROPERTIES DISCOVERY_TIMEOUT ${TETHER_TEST_DISCOVERY_TIMEOUT} TIMEOUT ${TETHER_TEST_TIMEOUT_30})

tether_add_test_executable(tether_model_identification_tests
    identification/test_ModelIdentification.cpp
)

target_include_directories(tether_model_identification_tests PRIVATE
    ${CMAKE_CURRENT_SOURCE_DIR}
    ${CMAKE_CURRENT_SOURCE_DIR}/../include
    ${CMAKE_CURRENT_SOURCE_DIR}/../include/tether
    ${CMAKE_CURRENT_SOURCE_DIR}/../src
)

target_link_libraries(tether_model_identification_tests
    tether_common
    tether_controls
    tether_motion_control
    tether_identification
    GTest::gtest_main
)

target_compile_definitions(tether_model_identification_tests PRIVATE
)

gtest_discover_tests(tether_model_identification_tests PROPERTIES DISCOVERY_TIMEOUT ${TETHER_TEST_DISCOVERY_TIMEOUT} TIMEOUT ${TETHER_TEST_TIMEOUT_30})

tether_add_test_executable(tether_simulation_identification_tests
    identification/test_SimulationIdentificationIntegration.cpp
)

target_include_directories(tether_simulation_identification_tests PRIVATE
    ${CMAKE_CURRENT_SOURCE_DIR}
    ${CMAKE_CURRENT_SOURCE_DIR}/../include
    ${CMAKE_CURRENT_SOURCE_DIR}/../include/tether
    ${CMAKE_CURRENT_SOURCE_DIR}/../src
)

target_link_libraries(tether_simulation_identification_tests
    tether_common
    tether_controls
    tether_motion_control
    tether_identification
    tether_simulation
    GTest::gtest_main
)

target_compile_definitions(tether_simulation_identification_tests PRIVATE
)

gtest_discover_tests(tether_simulation_identification_tests PROPERTIES DISCOVERY_TIMEOUT ${TETHER_TEST_DISCOVERY_TIMEOUT} TIMEOUT ${TETHER_TEST_TIMEOUT_30})

# =============================================================================
# Klipper protocol tests
# =============================================================================
if(TETHER_BUILD_KLIPPER)
    file(GLOB KLIPPER_TEST_SOURCES
        "${CMAKE_CURRENT_SOURCE_DIR}/klipper/*.cpp"
    )
    if(NOT TETHER_ENABLE_KLIPPER_JSON)
        list(FILTER KLIPPER_TEST_SOURCES EXCLUDE REGEX "test_klipper_(dict|config_ext|error_paths)\\.cpp$")
    endif()
    set(_klipper_test_defs "TETHER_ENABLE_KLIPPER=1")
    if(TETHER_ENABLE_PRESSURE_ADVANCE)
        list(APPEND _klipper_test_defs "TETHER_ENABLE_PRESSURE_ADVANCE=1")
    endif()
    set(_klipper_test_libs
        "tether_klipper;tether_common;tether_motion_planner;tether_gcode;tether_export;tether_controls;tether_simulation;tether_io_protocol")

    # The suite used to be a single ~120-TU binary: any header edit recompiled
    # everything and the link step stayed monolithic. Split it into per-domain
    # binaries so an edit rebuilds (and relinks) only the affected quarter and
    # the binaries build in parallel. Sources not matched by a group below fall
    # through to the "core" binary, so new test files are never dropped.
    set(_klipper_test_groups
        "host2:.*/test_klipper_host2_.*\\.cpp$"
        "motion:.*/test_klipper_(stepcompress|steppersync|itersolve|ir_motion|trapq|move_algebra|step_scheduler|steppers_rails|motion_dispatcher|motion_e2e|motion_ext|motion_translator|toolhead|extruder|gcode_move|gcode_executor|cnc_gcodes|homing|thermal|thermal_integration|heater_modules|temperature_probe|shaper_calibrate|tmc_advanced|tmc_host2|calibration|autotuning_bridge|posdrive|rotary_delta|polar_winch)\\.cpp$"
        "features:.*/test_klipper_(e1_endpoints|e2_features|e3_features|e4_wiring|e2e|e2e_ext|tier_b|tier_cd|tier_features|advanced|advanced_probes|audit_fixes|reliability|reliability_ext|led|display|tsl1401cl|can_hal|service_backend|uds|peripherals|filesystem|klippy_host|instance_motion|megaplan|extrusion_compensation|export_command_parser|test_gcode_export_move_parity|multi_mcu_sync|fake_helpers|test_helpers)\\.cpp$"
    )
    set(_klipper_remaining ${KLIPPER_TEST_SOURCES})
    set(_klipper_test_targets "")
    foreach(_group IN LISTS _klipper_test_groups)
        string(REGEX REPLACE ":.*$" "" _group_name "${_group}")
        string(REGEX REPLACE "^[^:]*:" "" _group_regex "${_group}")
        set(_group_sources ${_klipper_remaining})
        list(FILTER _group_sources INCLUDE REGEX "${_group_regex}")
        if(_group_sources)
            list(REMOVE_ITEM _klipper_remaining ${_group_sources})
            create_module_test_timeout(klipper_${_group_name}
                "${_group_sources}"
                "${_klipper_test_libs}"
                "${_klipper_test_defs}"
                120
            )
            list(APPEND _klipper_test_targets tether_klipper_${_group_name}_tests)
        endif()
    endforeach()
    if(_klipper_remaining)
        create_module_test_timeout(klipper_core
            "${_klipper_remaining}"
            "${_klipper_test_libs}"
            "${_klipper_test_defs}"
            120
        )
        list(APPEND _klipper_test_targets tether_klipper_core_tests)
    endif()

    # Backwards-compatible aggregate target: `--target tether_klipper_tests`
    # still builds the whole suite (as four binaries instead of one).
    add_custom_target(tether_klipper_tests DEPENDS ${_klipper_test_targets})

    unset(_klipper_test_groups)
    unset(_klipper_remaining)
    unset(_klipper_test_targets)
    unset(_klipper_test_libs)
    unset(_klipper_test_defs)
endif()

if(TETHER_BUILD_KLIPPER AND TETHER_ENABLE_KLIPPER_HTTP)
    file(GLOB KLIPPER_HTTP_TEST_SOURCES
        "${CMAKE_CURRENT_SOURCE_DIR}/klipper/http/*.cpp"
    )
    create_module_test_timeout(klipper_http
        "${KLIPPER_HTTP_TEST_SOURCES}"
        "tether_klipper_http;tether_klipper;tether_common;tether_motion_planner;tether_gcode;tether_export;tether_controls;tether_simulation;tether_io_protocol"
        "TETHER_ENABLE_KLIPPER=1;TETHER_ENABLE_KLIPPER_HTTP=1"
        120
    )
endif()

if(TETHER_ENABLE_COVERAGE)
    find_program(GCOVR_EXECUTABLE NAMES gcovr)
    if(GCOVR_EXECUTABLE)
        add_custom_target(coverage
            COMMAND ${CMAKE_CTEST_COMMAND} --output-on-failure
            COMMAND ${GCOVR_EXECUTABLE} -r ${CMAKE_SOURCE_DIR} --xml -o coverage.xml --html --html-details -o coverage.html
            WORKING_DIRECTORY ${CMAKE_BINARY_DIR}
            COMMENT "Running tests and generating coverage reports (coverage.xml, coverage.html)"
        )
    else()
        message(WARNING "gcovr not found; install 'gcovr' to enable 'coverage' target")
    endif()
endif()

# ---------------------------------------------------------------------------
# Kinematics ↔ Pinocchio integration test (test-only dependency).
# Finds pinocchio's CMake package; skipped silently when absent.
# ---------------------------------------------------------------------------
list(APPEND CMAKE_PREFIX_PATH /opt/openrobots)
list(APPEND CMAKE_MODULE_PATH ${CMAKE_CURRENT_SOURCE_DIR}/../cmake/finders)
# Pre-resolve pinocchio's transitive deps so the imported targets
# (Boost::filesystem etc.) exist before its config validates interfaces.
# Pre-resolve pinocchio's transitive deps. The Debian Boost CMake
# configs don't materialize Boost::<component> targets under
# find_dependency() in this layout, so declare them explicitly
# (plain shared libraries — test-only requirement).
foreach(_boost_comp filesystem serialization)
    if(NOT TARGET Boost::${_boost_comp})
        find_library(_boost_${_boost_comp}_LIB
            NAMES boost_${_boost_comp}
            PATHS /usr/lib/x86_64-linux-gnu /usr/lib /usr/local/lib)
        if(_boost_${_boost_comp}_LIB)
            add_library(Boost::${_boost_comp} SHARED IMPORTED GLOBAL)
            set_target_properties(Boost::${_boost_comp} PROPERTIES
                IMPORTED_LOCATION "${_boost_${_boost_comp}_LIB}"
                INTERFACE_INCLUDE_DIRECTORIES "/usr/include")
        endif()
    endif()
endforeach()
find_package(pinocchio CONFIG QUIET)
if(pinocchio_FOUND)
    message(STATUS "  tests: pinocchio ${pinocchio_VERSION} found — "
                   "kinematics integration test enabled")
    tether_add_test_executable(tether_kinematics_pinocchio_tests
        kinematics/test_kinematics_pinocchio.cpp
    )
    target_include_directories(tether_kinematics_pinocchio_tests PRIVATE
        ${CMAKE_CURRENT_SOURCE_DIR}
        ${CMAKE_CURRENT_SOURCE_DIR}/../include
    )
    target_link_libraries(tether_kinematics_pinocchio_tests PRIVATE
        tether_kinematics
        pinocchio::pinocchio
        pinocchio::pinocchio_parsers
        GTest::gtest_main
    )
    gtest_discover_tests(tether_kinematics_pinocchio_tests
        PROPERTIES DISCOVERY_TIMEOUT ${TETHER_TEST_DISCOVERY_TIMEOUT} TIMEOUT ${TETHER_TEST_TIMEOUT_120})
else()
    message(STATUS "  tests: pinocchio not found — kinematics "
                   "integration test skipped")
endif()

# Advanced robot-arm planning & control (JointPathOptimizer,
# CompliantRobotController) lives in the sibling TetherRobotControl
# repository which depends on tether_kinematics.

# =============================================================================
# Example-tool tests (currently the gcode_compare geometry/velocity core)
#
# Decision recorded here because the plan left it open: no generic
# "examples tests" executable existed, so this creates a dedicated
# `tether_examples_tests` binary that links the example's comparison core
# directly (no process spawning).
# =============================================================================
tether_add_test_executable(tether_examples_tests
    examples/GCodeCompareTests.cpp
    ${CMAKE_SOURCE_DIR}/examples/gcode_compare_core.cpp
)
target_include_directories(tether_examples_tests PRIVATE
    ${CMAKE_CURRENT_SOURCE_DIR}
    ${CMAKE_SOURCE_DIR}/examples
    ${CMAKE_CURRENT_SOURCE_DIR}/../include
    ${CMAKE_CURRENT_SOURCE_DIR}/../include/tether
)
target_link_libraries(tether_examples_tests PRIVATE
    tether_motion_planner
    tether_motion_geometry
    tether_gcode
    tether_common
    GTest::gtest
    GTest::gtest_main
)
gtest_discover_tests(tether_examples_tests
    TEST_PREFIX examples.
    PROPERTIES DISCOVERY_TIMEOUT ${TETHER_TEST_DISCOVERY_TIMEOUT} TIMEOUT ${TETHER_TEST_TIMEOUT_30}
)

# Build all configured test executables with `make tests` (or `ninja tests` / `cmake --build . --target tests`)
get_property(TETHER_ALL_TEST_TARGETS GLOBAL PROPERTY TETHER_ALL_TEST_TARGETS)
add_custom_target(tests DEPENDS ${TETHER_ALL_TEST_TARGETS})
