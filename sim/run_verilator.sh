#!/usr/bin/env bash
# ---------------------------------------------------------------------------
# Run testbenches with Verilator (MSYS2 UCRT64 build in C:\msys64).
# Usage (Git Bash):
#     ./sim/run_verilator.sh             # every test of run_all.sh
#     ./sim/run_verilator.sh system      # tests whose name contains "system"
#     ./sim/run_verilator.sh --lint      # lint every RTL module (-Wall), no simulation
# Same tests and pass rules as run_all.sh. Builds go to $TEMP/snn_vl/<test>.
#
# Setup (once):  winget install MSYS2.MSYS2, then in an MSYS2 shell
#     pacman -Syu
#     pacman -S mingw-w64-ucrt-x86_64-gcc mingw-w64-ucrt-x86_64-verilator make
# GCC 16 note: -fno-declone-ctor-dtor is required, otherwise -Os objects
# reference std::string "C4" constructors that libstdc++ does not export.
# ---------------------------------------------------------------------------
set -u
cd "$(dirname "$0")/.."
ROOT="$(pwd)"
MSYS_BASH=/c/msys64/usr/bin/bash.exe
[[ -x "$MSYS_BASH" ]] || { echo "MSYS2 not found at C:\\msys64 (see setup above)"; exit 2; }
vl() { "$MSYS_BASH" -lc "export MSYSTEM=UCRT64 PATH=/ucrt64/bin:\$PATH; $*"; }

# test lists and sources come from run_all.sh (single source of truth)
eval "$(sed -n '/^RTL=/p; /^CORE_ONLY=/p; /^CORE_RTL=/p; /^declare -A TB=(/,/^)/p; /^declare -A TOP=/,/)$/p; /^declare -A DEFS=/p; /^declare -A PRE=/p; /^declare -A ARGS=/p; /^FABRIC_TESTS=/,/"$/p; /^CORE_TESTS=/,/"$/p' sim/run_all.sh)"

OUT="${TEMP:-/tmp}/snn_vl"
mkdir -p "$OUT"
echo "simulator: $(vl verilator --version)"

VFLAGS="--binary --timing -j 0 -Wno-fatal -Wno-lint -Wno-style -Wno-TIMESCALEMOD -Wno-MULTIDRIVEN \
        -CFLAGS -fno-declone-ctor-dtor -CFLAGS -O1 -LDFLAGS -static --x-initial unique --x-assign unique"

if [[ "${1:-}" == "--lint" ]]; then
  vl "cd '$ROOT' && verilator --lint-only -Wall -Wno-PINCONNECTEMPTY --top-module snn_node_top_aup_zu3 $RTL"
  exit $?
fi

filter="${1:-}"
pass=0; fail=0; blocked=0
for t in $FABRIC_TESTS $CORE_TESTS; do
  [[ -n "$filter" && "$t" != *"$filter"* ]] && continue
  if [[ " $(echo $CORE_TESTS) " == *" $t "* ]]; then src="$CORE_RTL"; rundir="$ROOT/snn"; else src="$RTL"; rundir="$ROOT"; fi
  printf '%-28s ' "$t"
  start=$SECONDS
  obj="$OUT/$t"
  if [[ -n "${PRE[$t]:-}" ]] && ! bash "${PRE[$t]}" "$OUT" > "$OUT/$t.pre.log" 2>&1; then
    if grep -q "Permission denied" "$OUT/$t.pre.log"; then
      echo "BLOCKED (Windows Smart App Control refused the host program)"; blocked=$((blocked+1)); continue
    fi
    echo "PRE-STEP ERROR (see $OUT/$t.pre.log)"; fail=$((fail+1)); continue
  fi
  if ! vl "cd '$ROOT' && verilator $VFLAGS ${DEFS[$t]:-} --top-module ${TOP[$t]:-$t} --Mdir '$obj' -o sim $src ${TB[$t]}" \
        > "$OUT/$t.build.log" 2>&1; then
    echo "BUILD ERROR (see $OUT/$t.build.log)"; fail=$((fail+1)); continue
  fi
  built=$((SECONDS-start))
  (cd "$rundir" && "$obj/sim.exe" $(eval echo "${ARGS[$t]:-}") > "$OUT/$t.log" 2>&1) 2>>"$OUT/$t.log"
  if grep -q "Permission denied" "$OUT/$t.log"; then
    # Windows Smart App Control refuses unsigned executables without cloud reputation;
    # every freshly compiled model is such a file. Not a test result.
    echo "BLOCKED (Windows Smart App Control refused sim.exe)"; blocked=$((blocked+1)); continue
  fi
  if grep -q "TEST PASSED" "$OUT/$t.log" ||
     { grep -q "^PASS:" "$OUT/$t.log" && ! grep -qE "FAIL|ERROR" "$OUT/$t.log"; }; then
    echo "PASS  (build ${built} s, run $((SECONDS-start-built)) s)"; pass=$((pass+1))
  else
    echo "FAIL  (see $OUT/$t.log)"; fail=$((fail+1))
  fi
done
echo "----------------------------------------"
echo "passed: $pass   failed: $fail   blocked by Smart App Control: $blocked   logs: $OUT"
[[ $fail -eq 0 ]]
