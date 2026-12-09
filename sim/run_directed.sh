#!/usr/bin/env bash
# Build and run the short directed self-checking testbench tb/tb_arbiter.v.
# Exits non-zero if the testbench reports TB_FAIL.
set -euo pipefail
HERE="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
ROOT="$(cd "$HERE/.." && pwd)"
# shellcheck source=env.sh
source "$HERE/env.sh"
BUILD="${GSB_BUILD:-/tmp/gsb/build}"
mkdir -p "$BUILD"
IVL="${IVERILOG_BIN:-iverilog}"
VVP="${VVP_BIN:-vvp}"
"$IVL" -g2005 -Wall -o "$BUILD/tb_arbiter.vvp" \
  "$ROOT/rtl/arbiter.v" "$ROOT/tb/tb_arbiter.v"
"$VVP" "$BUILD/tb_arbiter.vvp" 2>&1 | tee "$ROOT/reports/tb_arbiter.log"
