cmake_minimum_required(VERSION 3.20)
project(NEREUS_RT VERSION 1.1.1 LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 20)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

option(NEREUS_RT_BUILD_TESTS "Build unit, parity, realtime, and fault-injection tests" ON)
option(NEREUS_RT_BUILD_BENCHMARKS "Build performance and scheduling benchmarks" ON)
option(NEREUS_RT_WARNINGS_AS_ERRORS "Enable strict warnings" OFF)
option(NEREUS_RT_BUILD_VALIDATION "Build extended validation runners" OFF)

# Platform detection & native link dependencies
if(CMAKE_SYSTEM_NAME STREQUAL "QNX")
    set(NEREUS_PLATFORM_TAG "qnx")
    set(NEREUS_PLATFORM_LIBS socket slog2 m)
    add_compile_definitions(NEREUS_PLATFORM_QNX=1 _QNX_SOURCE=1)
elseif(WIN32)
    set(NEREUS_PLATFORM_TAG "windows")
    set(NEREUS_PLATFORM_LIBS ws2_32 psapi shell32 bcrypt)
    add_compile_definitions(NEREUS_PLATFORM_WINDOWS=1 NOMINMAX=1 WIN32_LEAN_AND_MEAN=1)
    if(MINGW)
        add_link_options(-static-libgcc -static-libstdc++ -static)
    endif()
else()
    set(NEREUS_PLATFORM_TAG "linux")
    set(NEREUS_PLATFORM_LIBS pthread rt m)
    add_compile_definitions(NEREUS_PLATFORM_LINUX=1)
endif()

# Core portable mathematical & runtime library (zero external dependencies)
add_library(nereus_rt_core STATIC
    src/core/json.cpp
    src/core/vessel_profile.cpp
    src/dynamics/se2_physics.cpp
    src/dynamics/mmg_model.cpp
    src/estimation/ekf_do.cpp
    src/estimation/radar_associator.cpp
    src/inference/nrtw_weights.cpp
    src/inference/ph_neural_engine.cpp
    src/inference/ood_knn_gate.cpp
    src/prediction/trajectory_engine.cpp
    src/navigation/route_planner.cpp
    src/navigation/strategic_planner.cpp
    src/navigation/helmfish_eco.cpp
    src/navigation/vessel_controller.cpp
    src/colreg/colreg_engine.cpp
    src/collision/risk_engine.cpp
    src/scheduler/risk_adaptive_scheduler.cpp
    src/diagnostics/rt_metrics.cpp
    src/telemetry/maritime_world.cpp
    src/telemetry/scenario_generator.cpp
    src/ipc/wire_codec.cpp
)

target_include_directories(nereus_rt_core
    PUBLIC
        ${CMAKE_CURRENT_SOURCE_DIR}/include
        ${CMAKE_CURRENT_SOURCE_DIR}/src
)

if(MSVC)
    target_compile_options(nereus_rt_core PRIVATE /W4 /O2)
else()
    target_compile_options(nereus_rt_core PRIVATE -Wall -Wextra -Wpedantic)
    if(NEREUS_RT_WARNINGS_AS_ERRORS)
        target_compile_options(nereus_rt_core PRIVATE -Werror)
    endif()
endif()

# Platform runtime library (IPC, shared memory, monotonic clock, process supervisor, RT scheduling)
if(CMAKE_SYSTEM_NAME STREQUAL "QNX")
    add_library(nereus_rt_platform STATIC
        platform/qnx/qnx_ipc.cpp
        platform/qnx/qnx_clock_sched.cpp
        platform/qnx/qnx_process_mgr.cpp
        platform/qnx/qnx_resmgr.cpp
    )
elseif(WIN32)
    add_library(nereus_rt_platform STATIC
        platform/windows/win_ipc.cpp
        platform/windows/win_clock_sched.cpp
        platform/windows/win_process_mgr.cpp
        platform/windows/win_model_assets.cpp
    )
else()
    add_library(nereus_rt_platform STATIC
        platform/linux/linux_ipc.cpp
        platform/linux/linux_clock_sched.cpp
        platform/linux/linux_process_mgr.cpp
    )
endif()

target_include_directories(nereus_rt_platform
    PUBLIC
        ${CMAKE_CURRENT_SOURCE_DIR}/include
        ${CMAKE_CURRENT_SOURCE_DIR}/src
)
target_link_libraries(nereus_rt_platform PUBLIC nereus_rt_core ${NEREUS_PLATFORM_LIBS})

# Multi-process NEREUS RT service executables
set(NEREUS_SERVICES
    nereus_telemetry
    nereus_estimator
    nereus_neural
    nereus_predictor
    nereus_collision
    nereus_supervisor
)

foreach(svc ${NEREUS_SERVICES})
    if(svc STREQUAL "nereus_supervisor")
        add_executable(${svc} src/services/${svc}_main.cpp src/supervisor/http_gateway.cpp)
    else()
        add_executable(${svc} src/services/${svc}_main.cpp)
    endif()
    target_link_libraries(${svc} PRIVATE nereus_rt_platform nereus_rt_core ${NEREUS_PLATFORM_LIBS})
endforeach()

if(WIN32 AND NEREUS_RT_BUILD_VALIDATION)
    target_compile_definitions(nereus_neural PRIVATE NEREUS_RT_NEURAL_TEST_DELAYS=1)
endif()

# Standalone CLI / single-process & parity / demo runner
add_executable(nereus_rt_cli src/services/nereus_rt_cli.cpp)
target_link_libraries(nereus_rt_cli PRIVATE nereus_rt_platform nereus_rt_core ${NEREUS_PLATFORM_LIBS})

if(NEREUS_RT_BUILD_BENCHMARKS)
    add_executable(nereus_rt_bench benchmarks/bench_main.cpp)
    target_link_libraries(nereus_rt_bench PRIVATE nereus_rt_platform nereus_rt_core ${NEREUS_PLATFORM_LIBS})
    add_executable(nereus_rt_helmfish_bench benchmarks/helmfish_bench.cpp)
    target_link_libraries(nereus_rt_helmfish_bench PRIVATE nereus_rt_platform nereus_rt_core ${NEREUS_PLATFORM_LIBS})
endif()

if(NEREUS_RT_BUILD_VALIDATION)
    target_compile_definitions(nereus_rt_core PRIVATE NEREUS_RT_ECO_TEST_TRAFFIC=1)
    add_executable(nereus_validation_numerical validation/numerical.cpp)
    target_link_libraries(nereus_validation_numerical PRIVATE nereus_rt_core)
    add_executable(nereus_validation_replay validation/replay.cpp)
    target_link_libraries(nereus_validation_replay PRIVATE nereus_rt_platform)
    add_executable(nereus_validation_dataset tools/training/n3_data_gen.cpp)
    target_link_libraries(nereus_validation_dataset PRIVATE nereus_rt_platform)
    add_executable(nereus_validation_prediction validation/prediction_eval.cpp)
    target_link_libraries(nereus_validation_prediction PRIVATE nereus_rt_core)
    add_executable(nereus_validation_ipc validation/ipc_probe.cpp)
    target_link_libraries(nereus_validation_ipc PRIVATE nereus_rt_platform)
    add_executable(nereus_validation_sensor validation/sensor_faults.cpp)
    target_link_libraries(nereus_validation_sensor PRIVATE nereus_rt_core)
    add_executable(nereus_validation_timing validation/live_timing.cpp)
    target_link_libraries(nereus_validation_timing PRIVATE nereus_rt_platform)
    if(CMAKE_SYSTEM_NAME STREQUAL "QNX")
        add_executable(nereus_validation_qnx_lifecycle validation/qnx_lifecycle.cpp)
        target_link_libraries(nereus_validation_qnx_lifecycle PRIVATE nereus_rt_platform nereus_rt_core ${NEREUS_PLATFORM_LIBS})
    endif()
endif()

if(NEREUS_RT_BUILD_TESTS)
    enable_testing()
    add_executable(nereus_rt_unit_tests tests/unit/test_core_math.cpp)
    target_link_libraries(nereus_rt_unit_tests PRIVATE nereus_rt_platform nereus_rt_core ${NEREUS_PLATFORM_LIBS})
    add_test(NAME unit_core_math COMMAND nereus_rt_unit_tests)

    add_executable(nereus_rt_helmfish_eco_tests tests/colreg/test_helmfish_eco.cpp)
    target_link_libraries(nereus_rt_helmfish_eco_tests PRIVATE nereus_rt_core)
    add_test(NAME helmfish_eco COMMAND nereus_rt_helmfish_eco_tests)

    add_executable(nereus_rt_colreg_tests tests/colreg/test_colreg_suite.cpp)
    target_link_libraries(nereus_rt_colreg_tests PRIVATE nereus_rt_platform nereus_rt_core ${NEREUS_PLATFORM_LIBS})
    add_test(NAME colreg_and_navigation COMMAND nereus_rt_colreg_tests)

    add_executable(nereus_rt_parity_tests tests/parity/test_parity.cpp)
    target_link_libraries(nereus_rt_parity_tests PRIVATE nereus_rt_platform nereus_rt_core ${NEREUS_PLATFORM_LIBS})
    add_test(NAME parity_open_baseline COMMAND nereus_rt_parity_tests ${CMAKE_CURRENT_SOURCE_DIR} --open)
    add_test(NAME parity_griffith COMMAND nereus_rt_parity_tests ${CMAKE_CURRENT_SOURCE_DIR} --griffith)

    add_executable(nereus_rt_integration_tests tests/integration/test_multiprocess_pipeline.cpp)
    target_link_libraries(nereus_rt_integration_tests PRIVATE nereus_rt_platform nereus_rt_core ${NEREUS_PLATFORM_LIBS})
    add_test(NAME integration_multiprocess COMMAND nereus_rt_integration_tests ${CMAKE_BINARY_DIR})

    add_executable(nereus_rt_fault_tests tests/fault_injection/test_fault_recovery.cpp)
    target_link_libraries(nereus_rt_fault_tests PRIVATE nereus_rt_platform nereus_rt_core ${NEREUS_PLATFORM_LIBS})
    add_test(NAME fault_injection_recovery COMMAND nereus_rt_fault_tests ${CMAKE_BINARY_DIR})
    set_tests_properties(unit_core_math colreg_and_navigation integration_multiprocess
        fault_injection_recovery PROPERTIES WORKING_DIRECTORY ${CMAKE_CURRENT_SOURCE_DIR})
    if(NEREUS_RT_BUILD_VALIDATION)
        add_test(NAME validation_numerical_smoke COMMAND nereus_validation_numerical 20261210 1024)
        add_test(NAME validation_replay_smoke COMMAND nereus_validation_replay 20261210 48 2)
        add_test(NAME validation_sensor_smoke COMMAND nereus_validation_sensor)
        add_test(NAME validation_navigation_deterministic COMMAND nereus_rt_colreg_tests --phase6-deterministic)
        set_tests_properties(validation_navigation_deterministic PROPERTIES WORKING_DIRECTORY ${CMAKE_CURRENT_SOURCE_DIR})
        if(CMAKE_SYSTEM_NAME STREQUAL "QNX")
            add_test(NAME validation_qnx_ipc_timeout COMMAND nereus_validation_ipc)
            add_test(NAME validation_qnx_lifecycle COMMAND nereus_validation_qnx_lifecycle 100)
        else()
            add_test(NAME validation_host_ipc_timeout COMMAND nereus_validation_ipc)
            if(WIN32)
                find_package(Python3 COMPONENTS Interpreter QUIET)
                if(Python3_Interpreter_FOUND)
                    add_test(NAME validation_windows_neural_reliability
                        COMMAND "${Python3_EXECUTABLE}" "${CMAKE_CURRENT_SOURCE_DIR}/validation/windows_neural_reliability.py"
                            --build "$<TARGET_FILE_DIR:nereus_supervisor>" --out "${CMAKE_BINARY_DIR}/neural-reliability")
                    set_tests_properties(validation_windows_neural_reliability PROPERTIES RUN_SERIAL TRUE TIMEOUT 180)
                endif()
            endif()
        endif()
    endif()
endif()
