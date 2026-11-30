#!/usr/bin/env bash
# ---------------------------------------------------------------------------
# Resource estimate of the AUP-ZU3 board top with Yosys (no Vivado needed).
# Usage (Git Bash):  ./scripts/synth_estimate.sh [IS_MASTER (0|1), default 1]
# Prints LUT / FF / BRAM36 / DSP counts for XCZU3EG (synth_xilinx -family xcup).
# Not a substitute for Vivado: no timing, no placement; numbers are close but not exact.
#
# Needs the OSS CAD Suite (yosys + slang plugin, C:\oss-cad-suite). Windows Smart App
# Control blocks the suite's yosys-abc.exe on this PC, so LUT mapping uses MSYS2's ABC
# (pacman -S mingw-w64-ucrt-x86_64-yosys) when it is installed.
# ---------------------------------------------------------------------------
set -u
cd "$(dirname "$0")/.."
eval "$(sed -n '/^RTL=/p; /^CORE_ONLY=/p' sim/run_all.sh)"
MASTER="${1:-1}"
export PATH="/c/oss-cad-suite/bin:/c/oss-cad-suite/lib:$PATH:/c/msys64/ucrt64/bin"
ABC_EXE=""
[[ -x /c/msys64/ucrt64/bin/yosys-abc.exe ]] && ABC_EXE="-exe C:/msys64/ucrt64/bin/yosys-abc.exe"
OUT="${TEMP:-/tmp}/snn_synth"; mkdir -p "$OUT"
TOP=snn_fpga_top_aup_zu3
yosys -m slang -l "$OUT/synth_master$MASTER.log" -p "
  read_slang -D SYNTHESIS scripts/xilinx_primitive_blackboxes.sv $RTL $CORE_ONLY rtl/$TOP.sv --top $TOP -G IS_MASTER=$MASTER;
  synth_xilinx -family xcup -top $TOP -flatten -run :map_luts;
  opt_expr -mux_undef -noclkinv; abc9 $ABC_EXE -luts 2:2,3,6:5,10,20; clean;
  xilinx_srl -fixed -minlen 3; techmap -map +/xilinx/lut_map.v -map +/xilinx/cells_map.v -D LUT_WIDTH=6;
  xilinx_dffopt; opt_lut_ins -tech xilinx;
  synth_xilinx -family xcup -top $TOP -flatten -run finalize:check;
  tee -o $OUT/stat_master$MASTER.txt stat -tech xilinx" > /dev/null || { echo "yosys failed, see $OUT/synth_master$MASTER.log"; exit 1; }
awk -v m="$MASTER" '
  /LUT[1-6]$/ {lut += $1} /SRL16E|SRLC32E/ {lut += $1} /RAM32M16/ {lutram += 8 * $1}
  /FDRE|FDSE|FDCE|FDPE/ {ff += $1} /RAMB36E2/ {b36 += $1} /RAMB18E2/ {b18 += $1} /DSP48E2/ {dsp += $1}
  END {
    printf "XCZU3EG estimate, IS_MASTER=%s\n", m
    printf "  LUT     %7d / 70560  (%4.1f%%)  (+%d as LUTRAM)\n", lut, 100*lut/70560, lutram
    printf "  FF      %7d / 141120 (%4.1f%%)\n", ff, 100*ff/141120
    printf "  BRAM36  %7.1f / 216    (%4.1f%%)\n", b36 + b18/2, 100*(b36 + b18/2)/216
    printf "  DSP     %7d / 360    (%4.1f%%)\n", dsp, 100*dsp/360
  }' "$OUT/stat_master$MASTER.txt"
