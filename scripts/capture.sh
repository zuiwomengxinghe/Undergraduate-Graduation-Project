#!/usr/bin/env bash
set -eo pipefail
repo=$(cd "$(dirname "$0")/.." && pwd)
export UGP_PRIVATE_XVFB=1
exec xvfb-run -a -s "-screen 0 1600x900x24 +extension GLX -nolisten tcp" \
  bash "$repo/scripts/run.sh" flight "$@" --capture
