cmake_minimum_required(VERSION 3.20)
project(NEREUS_RT VERSION 1.0.0 LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 20)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

option(NEREUS_RT_BUILD_TESTS "Build unit, parity, realtime, and fault-injection tests" ON)
option(NEREUS_RT_BUILD_BENCHMARKS "Build performance and scheduling benchmarks" ON)
option(NEREUS_RT_WARNINGS_AS_ERRORS "Enable strict warnings" OFF)

# Platform detection & native link dependencies
if(CMAKE_SYSTEM_NAME STREQUAL "QNX")
    set(NEREUS_PLATFORM_TAG "qnx")
    set(NEREUS_PLATFORM_LIBS socket slog2 m)
    add_compile_definitions(NEREUS_PLATFORM_QNX=1 _QNX_SOURCE=1)
elseif(WIN32)
    set(NEREUS_PLATFORM_TAG "windows")
    set(NEREUS_PLATFORM_LIBS ws2_32 psapi)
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

# Standalone CLI / single-process & parity / demo runner
add_executable(nereus_rt_cli src/services/nereus_rt_cli.cpp)
target_link_libraries(nereus_rt_cli PRIVATE nereus_rt_platform nereus_rt_core ${NEREUS_PLATFORM_LIBS})

if(NEREUS_RT_BUILD_BENCHMARKS)
    add_executable(nereus_rt_bench benchmarks/bench_main.cpp)
    target_link_libraries(nereus_rt_bench PRIVATE nereus_rt_platform nereus_rt_core ${NEREUS_PLATFORM_LIBS})
    add_executable(nereus_rt_helmfish_bench benchmarks/helmfish_bench.cpp)
    target_link_libraries(nereus_rt_helmfish_bench PRIVATE nereus_rt_platform nereus_rt_core ${NEREUS_PLATFORM_LIBS})
endif()

if(NEREUS_RT_BUILD_TESTS)
    enable_testing()
    add_executable(nereus_rt_unit_tests tests/unit/test_core_math.cpp)
    target_link_libraries(nereus_rt_unit_tests PRIVATE nereus_rt_platform nereus_rt_core ${NEREUS_PLATFORM_LIBS})
    add_test(NAME unit_core_math COMMAND nereus_rt_unit_tests)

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
endif()
