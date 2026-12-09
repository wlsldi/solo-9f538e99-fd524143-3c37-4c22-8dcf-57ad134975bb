#!/usr/bin/env bash
# Synthesize rtl/arbiter.v with Yosys and print latch / flip-flop counts.
set -euo pipefail
HERE="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
ROOT="$(cd "$HERE/.." && pwd)"
# shellcheck source=env.sh
source "$HERE/env.sh"
BUILD="${GSB_BUILD:-/tmp/gsb/build}"
mkdir -p "$BUILD"
YOSYS="${YOSYS_BIN:-yosys}"
RTL="${ARBITER_RTL:-$ROOT/rtl/arbiter.v}"
cat > "$BUILD/synth_arbiter.ys" <<EOF
read_verilog -sv $RTL
hierarchy -top arbiter
proc
opt -full
techmap
dfflegalize -cell \$_DFF_P_ 0 -cell \$_DFF_PP0_ 0
opt -full
check
stat
stat -json
EOF
"$YOSYS" -s "$BUILD/synth_arbiter.ys" 2>&1 | tee "$ROOT/reports/synth_arbiter.log"
