#!/usr/bin/env bash
# Build only. Does not connect to the IPC or run any controller.
set -euo pipefail
cd "$(dirname "$0")/../SpeedJog"
if [[ -e bin/robot_frame.json ]]; then
  echo "Calibrated workstation found. Use a separate clean checkout for a generic build." >&2
  exit 1
fi
mkdir -p bin build/vendor
bash tools/build_vendor_deps.sh
make -B -f Makefile.vendor -j3 all bin/program_planner.vendor bin/check_segment.vendor
for name in check_program_upload program_planner check_segment; do
  install -m 755 "bin/$name.vendor" "bin/$name"
done
