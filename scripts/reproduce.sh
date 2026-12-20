#!/usr/bin/env bash
# Run in a new folder. No ROS master or graphical session is needed in advance.
set -eo pipefail
cd "$(dirname "$0")/.."
export UGP_WS="${UGP_WS:-$HOME/ego_ws}"
export OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 MPLBACKEND=Agg PYTHONDONTWRITEBYTECODE=1
mode=${1:-smoke}
case "$mode" in
  -h|--help)
    echo 'Usage: bash scripts/reproduce.sh MODE [new-folder]'
    echo 'Modes: smoke primary replication supplement footprint recovery'
    echo '       pilot-cloud guide complex reverse terminal adaptive adaptive-reverse'
    echo '       envelope envelope-reverse layers layers-reverse full'
    echo 'Default: smoke. Existing folders are preserved.'
    exit 0 ;;
  smoke|primary|replication|supplement|footprint|pilot-cloud|guide|complex|reverse|terminal|adaptive|adaptive-reverse|envelope|envelope-reverse|layers|layers-reverse|recovery|full) ;;
  *) echo 'Usage: bash scripts/reproduce.sh [smoke|primary|replication|supplement|footprint|pilot-cloud|guide|complex|reverse|terminal|adaptive|adaptive-reverse|envelope|envelope-reverse|layers|layers-reverse|recovery|full] [new-folder]' >&2; exit 2;;
esac
if [[ ! -x "$UGP_WS/devel/lib/ego_planner/ego_guard_node" ]]; then
  echo "Build the paired workspace first with bash scripts/build.sh" >&2
  exit 1
fi
if [[ -n "${2:-}" ]]; then
  mkdir -p -- "$(dirname "$2")"
  mkdir -- "$2"
  target=$(realpath "$2")
else
  target=$(mktemp -d "$HOME/ugp-run-XXXXXXXX")
fi
echo "Output folder: $target"
trap 'echo "Current run: $target"' EXIT

run_local_set() {
  local split=$1 out="$target/$1"
  bash scripts/run.sh bench "$split" "$out" --repeats "$2"
  python3 analysis/evaluate.py "$out"
  python3 analysis/independent_check.py "$out"
  python3 analysis/distance_check.py "$out"
  python3 scripts/collect.py local "$out" "$target/archive/$split"
}

run_flight_pairs() {
  local batch=$1 out="$target/$1"
  shift
  python3 scripts/series.py "$out" "$@"
  python3 analysis/flights.py "$out"
  python3 analysis/attitude.py "$out"
  python3 scripts/collect.py flights "$out" "$target/archive/$batch"
  python3 scripts/exit_status.py "$out" "$target/archive/engineering/$batch-exits.csv"
}

# Build the replication in an independent catkin workspace, leaving the
# caller's workspace unchanged for the next group.
run_replication() (
  export UGP_WS="$target/replication_ws"
  bash scripts/build.sh
  run_flight_pairs replication
)

run_cloud_pairs() {
  local batch=$1 out="$target/$1"
  shift
  python3 scripts/complex_run.py "$out" "$@"
  python3 scripts/collect.py complex "$out" "$target/archive/$batch"
  python3 scripts/exit_status.py "$out" "$target/archive/engineering/$batch-exits.csv"
}

run_recovery() (
  local build="$target/recovery-build" archive="$target/archive/recovery"
  local dataset="$target/archive/test" split
  if [[ ! -f "$dataset/measurements.csv.gz" ]]; then dataset="$PWD/results/test"; fi
  source "$UGP_WS/devel/setup.bash"
  cmake -S recovery -B "$build" -DCMAKE_BUILD_TYPE=Release -DUGP_ROS_CHECK=ON
  cmake --build "$build" -j "${JOBS:-3}"
  (cd "$build" && ctest --output-on-failure)
  python3 recovery/run.py "$build/recover_bench" "$archive/test" \
    --source "$dataset" --clearance "$build/clearance_bench"
  python3 recovery/run.py "$build/recover_bench" "$archive/holdout" \
    --new-seeds --clearance "$build/clearance_bench"
  for split in test holdout; do
    if [[ "$split" == holdout ]]; then dataset="$archive/holdout"; fi
    python3 recovery/ros_check.py "$build/recover_grid" "$archive/$split" --source "$dataset"
    python3 recovery/check.py "$archive/$split" --source "$dataset" --write --binary "$build/recover_bench"
  done
)

case "$mode" in
  smoke)
    run_local_set smoke 2
    for method in base guard; do
      bash scripts/run.sh flight slalom "$method" "$target/flights/slalom_01_$method"
    done
    python3 analysis/flights.py "$target/flights"
    python3 analysis/attitude.py "$target/flights"
    python3 scripts/collect.py flights "$target/flights" "$target/archive/flights"
    ;;
  primary) run_flight_pairs flights ;;
  replication) run_replication ;;
  supplement) run_flight_pairs reserve --supplement ;;
  footprint) run_flight_pairs footprint --footprint ;;
  pilot-cloud) run_cloud_pairs complex_pilot --pilot ;;
  guide) run_cloud_pairs complex_guide --guide ;;
  reverse) run_cloud_pairs reverse --reverse ;;
  terminal) run_cloud_pairs terminal --terminal ;;
  adaptive) run_cloud_pairs adaptive --adaptive ;;
  adaptive-reverse) run_cloud_pairs adaptive_reverse --adaptive-reverse ;;
  envelope-reverse) run_cloud_pairs envelope_reverse --envelope-reverse ;;
  envelope) run_cloud_pairs envelope --envelope ;;
  layers-reverse) run_cloud_pairs layers_reverse --layers-reverse ;;
  layers) run_cloud_pairs layers --layers ;;
  recovery) run_recovery ;;
  complex) run_cloud_pairs complex ;;
  full)
    run_local_set pilot 7
    run_local_set test 7
    run_flight_pairs flights
    run_flight_pairs reserve --supplement
    run_replication
    run_flight_pairs footprint --footprint
    run_recovery
    run_cloud_pairs complex_pilot --pilot
    run_cloud_pairs complex_guide --guide
    run_cloud_pairs complex
    run_cloud_pairs reverse --reverse
    run_cloud_pairs terminal --terminal
    run_cloud_pairs adaptive_reverse --adaptive-reverse
    run_cloud_pairs adaptive --adaptive
    run_cloud_pairs envelope_reverse --envelope-reverse
    run_cloud_pairs envelope --envelope
    run_cloud_pairs layers_reverse --layers-reverse
    run_cloud_pairs layers --layers
    cp -R results/complex/maps "$target/archive/complex/maps"
    python3 analysis/terminal.py --root "$target/archive" \
      --probe "$UGP_WS/devel/lib/ego_planner/terminal_probe"
    if [[ -f "$target/archive/reverse/perlin127_01_guard/mission.json" ]]; then
      python3 analysis/resolution.py --root "$target/archive" \
        --probe "$UGP_WS/devel/lib/ego_planner/route_probe"
    fi
    python3 analysis/overview.py --root "$target/archive"
    python3 analysis/swept.py --root "$target/archive"
    python3 analysis/figures.py --root "$target/archive"
    ;;
esac

if [[ $mode != recovery ]]; then
  printf 'Replay this run with: python3 tools/review/server.py --results %q\n' "$target/archive"
fi
