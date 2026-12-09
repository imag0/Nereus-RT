#!/bin/sh
set -eu

ROOT_DIR=$(CDPATH= cd -- "$(dirname -- "$0")/.." && pwd)
BUILD_DIR="$ROOT_DIR/build/linux-release"
mkdir -p "$BUILD_DIR"

CXX=${CXX:-g++}
CXXFLAGS="-std=c++20 -O3 -DNDEBUG -Wall -Wextra -DNEREUS_PLATFORM_LINUX=1 -I$ROOT_DIR/include -I$ROOT_DIR/src"
LDFLAGS="-lpthread -lrt -lm"

CORE_SRCS="
$ROOT_DIR/src/core/json.cpp
$ROOT_DIR/src/core/vessel_profile.cpp
$ROOT_DIR/src/dynamics/se2_physics.cpp
$ROOT_DIR/src/dynamics/mmg_model.cpp
$ROOT_DIR/src/estimation/ekf_do.cpp
$ROOT_DIR/src/estimation/radar_associator.cpp
$ROOT_DIR/src/inference/nrtw_weights.cpp
$ROOT_DIR/src/inference/ph_neural_engine.cpp
$ROOT_DIR/src/inference/ood_knn_gate.cpp
$ROOT_DIR/src/prediction/trajectory_engine.cpp
$ROOT_DIR/src/navigation/route_planner.cpp
$ROOT_DIR/src/navigation/strategic_planner.cpp
$ROOT_DIR/src/navigation/vessel_controller.cpp
$ROOT_DIR/src/colreg/colreg_engine.cpp
$ROOT_DIR/src/collision/risk_engine.cpp
$ROOT_DIR/src/scheduler/risk_adaptive_scheduler.cpp
$ROOT_DIR/src/diagnostics/rt_metrics.cpp
$ROOT_DIR/src/telemetry/maritime_world.cpp
$ROOT_DIR/src/telemetry/scenario_generator.cpp
$ROOT_DIR/src/ipc/wire_codec.cpp
"

PLAT_SRCS="
$ROOT_DIR/platform/linux/linux_ipc.cpp
$ROOT_DIR/platform/linux/linux_clock_sched.cpp
$ROOT_DIR/platform/linux/linux_process_mgr.cpp
"

CORE_OBJS=""
for s in $CORE_SRCS $PLAT_SRCS; do
    obj="$BUILD_DIR/$(basename "$s" .cpp).o"
    echo "CXX $s"
    $CXX $CXXFLAGS -c "$s" -o "$obj"
    CORE_OBJS="$CORE_OBJS $obj"
done

build_bin() {
    name="$1"
    shift
    echo "LINK $name"
    $CXX $CXXFLAGS "$@" $CORE_OBJS -o "$BUILD_DIR/$name" $LDFLAGS
}

build_bin nereus_telemetry "$ROOT_DIR/src/services/nereus_telemetry_main.cpp"
build_bin nereus_estimator "$ROOT_DIR/src/services/nereus_estimator_main.cpp"
build_bin nereus_neural "$ROOT_DIR/src/services/nereus_neural_main.cpp"
build_bin nereus_predictor "$ROOT_DIR/src/services/nereus_predictor_main.cpp"
build_bin nereus_collision "$ROOT_DIR/src/services/nereus_collision_main.cpp"
build_bin nereus_supervisor "$ROOT_DIR/src/services/nereus_supervisor_main.cpp" "$ROOT_DIR/src/supervisor/http_gateway.cpp"
build_bin nereus_rt_cli "$ROOT_DIR/src/services/nereus_rt_cli.cpp"
build_bin nereus_rt_bench "$ROOT_DIR/benchmarks/bench_main.cpp"
build_bin nereus_rt_helmfish_bench "$ROOT_DIR/benchmarks/helmfish_bench.cpp"
build_bin nereus_rt_unit_tests "$ROOT_DIR/tests/unit/test_core_math.cpp"
build_bin nereus_rt_colreg_tests "$ROOT_DIR/tests/colreg/test_colreg_suite.cpp"
build_bin nereus_rt_parity_tests "$ROOT_DIR/tests/parity/test_parity.cpp"
build_bin nereus_rt_integration_tests "$ROOT_DIR/tests/integration/test_multiprocess_pipeline.cpp"
build_bin nereus_rt_fault_tests "$ROOT_DIR/tests/fault_injection/test_fault_recovery.cpp"

echo "Linux build complete in $BUILD_DIR"
