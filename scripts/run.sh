#!/usr/bin/env bash
set -eo pipefail
repo=$(cd "$(dirname "$0")/.." && pwd)
export UGP_WS="${UGP_WS:-$HOME/ego_ws}"
case "${1:-}" in
  -h|--help)
    echo 'Usage: bash scripts/run.sh bench|flight --help'
    echo 'Example: bash scripts/run.sh bench smoke "$HOME/ugp-example" --repeats 2'
    exit 0 ;;
esac
# Catkin reads the caller's positional arguments. Isolate it so options such
# as --help reach this script's own parser.
load_ugp_environment() {
  source "$UGP_WS/devel/setup.bash"
}
load_ugp_environment
export OMP_NUM_THREADS=1 OPENBLAS_NUM_THREADS=1 MPLBACKEND=Agg
cd "$repo"
case "${1:-}" in
  bench) shift; exec python3 scripts/benchmark.py "$@";;
  flight) shift; exec python3 scripts/flight.py "$@";;
  *) echo 'Usage: bash scripts/run.sh bench|flight --help' >&2; exit 2;;
esac
