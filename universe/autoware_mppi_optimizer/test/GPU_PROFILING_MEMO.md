# MPPI GPU profiling memo

Compare the instrumented base (`planning` `c153c7e48`, vendor `cc3104c`) with the candidate
(`planning` `cfda985b2`, vendor `ffbc443`) on the same GPU. The first planning commit has base
optimizer behavior plus the standalone benchmark. Use separate workspaces so each executable loads
the matching optimizer and vendor libraries. Run the commands below in one Bash session.

## 1. Prepare and build both workspaces

Set `BASE_WS` and `CAND_WS` to the two **absolute workspace paths**. In each workspace, use the
normal Autoware build environment and check these revisions before building:

| Workspace | `src/autoware/planning` | `src/vendor/mppi_generic_vendor` |
| --- | --- | --- |
| Base | `c153c7e48` | `cc3104c` |
| Candidate | `cfda985b2` | `ffbc443` |

```bash
export BASE_WS=/absolute/path/to/base-workspace
export CAND_WS=/absolute/path/to/candidate-workspace
git -C "$BASE_WS/src/autoware/planning" switch --detach c153c7e48
git -C "$BASE_WS/src/vendor/mppi_generic_vendor" switch --detach cc3104c
git -C "$CAND_WS/src/autoware/planning" switch --detach cfda985b2
git -C "$CAND_WS/src/vendor/mppi_generic_vendor" switch --detach ffbc443
for mppi_ws in "$BASE_WS" "$CAND_WS"; do
  git -C "$mppi_ws/src/autoware/planning" rev-parse --short HEAD
  git -C "$mppi_ws/src/vendor/mppi_generic_vendor" rev-parse --short HEAD
  (cd "$mppi_ws" && colcon build --packages-select MPPI-Generic autoware_mppi_optimizer \
    --cmake-force-configure --cmake-args -DCMAKE_BUILD_TYPE=Release \
    -DBUILD_TESTING=ON -DMPPI_BUILD_PERFORMANCE_BENCHMARKS=ON)
done
```

Rebuild both packages after changing either revision. Confirm that each
`build/autoware_mppi_optimizer/test_performance_benchmarks` exists and that `ldd` resolves its
`libfirst_order_dubins_mppi.so` from the intended workspace.

## 2. Collect comparable latency results

Use one cost profile and one vehicle profile for both runs. This example uses the candidate's
shipped profiles; replace them with target profiles if desired. The five scenes below exist in
both benchmark versions. Run on an otherwise idle GPU with the target power and clock policy.

```bash
export MPPI_BENCHMARK_COST_PROFILE="$CAND_WS/src/autoware/planning/universe/autoware_mppi_optimizer/config/mppi_optimizer.param.yaml"
export MPPI_BENCHMARK_VEHICLE_PROFILE="$CAND_WS/src/autoware/planning/universe/autoware_mppi_optimizer/test/data/performance_vehicle.yaml"
export MPPI_BENCHMARK_ENVIRONMENT='record GPU power mode, clock policy, and other GPU users here'
mppi_filter='MppiPerformanceBenchmark.FreeSpaceCached:MppiPerformanceBenchmark.Hairpin256Cached:MppiPerformanceBenchmark.StaticObstacles64Cached:MppiPerformanceBenchmark.StaticObstacleGeometryUpdates:MppiPerformanceBenchmark.GridBoundaryCrossings'

for mppi_round in 1 2 3 4; do
  if ((mppi_round % 2)); then mppi_order=(base candidate); else mppi_order=(candidate base); fi
  for mppi_variant in "${mppi_order[@]}"; do
    if [[ $mppi_variant == base ]]; then mppi_ws=$BASE_WS; else mppi_ws=$CAND_WS; fi
    (
      cd "$mppi_ws"
      source install/setup.bash
      MPPI_BENCHMARK_WARMUP=10 MPPI_BENCHMARK_SAMPLES=100 \
      MPPI_BENCHMARK_ITERATIONS=10 MPPI_BENCHMARK_PHASE_TIMING=0 \
      MPPI_BENCHMARK_OUTPUT_DIR="$mppi_ws/mppi_benchmark_results/${mppi_variant}_${mppi_round}" \
      build/autoware_mppi_optimizer/test_performance_benchmarks --gtest_filter="$mppi_filter"
    )
  done
done
```

Keep the JSON files and console output. For each matching scene and round, require
`measurements_valid: true`, zero unexpected outcomes, and matching `iterations`, `rollouts`,
`horizon`, inputs, and profiles. Compare `wall.median_ms` and `wall.p95_ms` across paired runs;
the first optimizer call is separate from these warm samples. The candidate benchmark forces the
split rollout kernel. Check `rollout_kernel` in both reports: if the base chooses `combined`,
resolve the kernel-choice mismatch before using these results as a matched speed comparison.

## 3. Capture an Nsight Systems timeline for each build

Run this after the unprofiled measurements. It captures CUDA kernels, API calls, and NVTX ranges
for the shared hairpin scene. Inspect the warm calls in each `.nsys-rep`; profiler-run latency is
not part of step 2's comparison.

```bash
for mppi_variant in base candidate; do
  if [[ $mppi_variant == base ]]; then mppi_ws=$BASE_WS; else mppi_ws=$CAND_WS; fi
  (
    cd "$mppi_ws"
    source install/setup.bash
    mkdir -p profiles
    MPPI_BENCHMARK_WARMUP=10 MPPI_BENCHMARK_SAMPLES=20 \
    MPPI_BENCHMARK_ITERATIONS=10 MPPI_BENCHMARK_PHASE_TIMING=0 \
    MPPI_BENCHMARK_OUTPUT_DIR="$mppi_ws/profiles/${mppi_variant}_json" \
    nsys profile --trace=cuda,nvtx --sample=none --cpuctxsw=none \
      --output="$mppi_ws/profiles/${mppi_variant}_hairpin" \
      build/autoware_mppi_optimizer/test_performance_benchmarks \
      --gtest_filter=MppiPerformanceBenchmark.Hairpin256Cached
    nsys stats --report cuda_gpu_kern_sum,cuda_api_sum,nvtx_sum \
      "$mppi_ws/profiles/${mppi_variant}_hairpin.nsys-rep"
  )
done
```

If the timelines show split rollout kernels in both builds, use Nsight Compute on the cost
kernel to investigate the source of any gain. The launch skip below passes 10 warmup calls ×
10 optimizer iterations. Check that each report contains three cost launches. Nsight Compute
may require GPU performance-counter access on the target machine.

```bash
cd "$CAND_WS"
source install/setup.bash
MPPI_BENCHMARK_WARMUP=10 MPPI_BENCHMARK_SAMPLES=3 \
MPPI_BENCHMARK_ITERATIONS=10 MPPI_BENCHMARK_PHASE_TIMING=0 \
MPPI_BENCHMARK_OUTPUT_DIR="$CAND_WS/profiles/candidate_ncu_json" \
ncu --set full --replay-mode kernel --clock-control none \
  --nvtx --nvtx-include 'MPPI\/rollout_cost/' \
  --kernel-name 'regex:rolloutCostKernel' --launch-skip 100 --launch-count 3 \
  --export "$CAND_WS/profiles/candidate_cost" \
  build/autoware_mppi_optimizer/test_performance_benchmarks \
  --gtest_filter=MppiPerformanceBenchmark.Hairpin256Cached
```

The candidate has a dedicated `MPPI/rollout_cost` range; the base does not. Use the base's
Nsight Systems timeline to select its corresponding kernel and an appropriate Nsight Compute
filter. Interpret kernel counters separately from unprofiled call latency.

CLI references: [Nsight Systems](https://docs.nvidia.com/nsight-systems/UserGuide/) and
[Nsight Compute](https://docs.nvidia.com/nsight-compute/NsightComputeCli/).
