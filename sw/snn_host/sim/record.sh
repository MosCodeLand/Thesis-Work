#!/usr/bin/env bash
# Builds snn_host_record (MSYS2 UCRT64 gcc) and records the 3-FPGA MNIST host script.
# Usage: sw/snn_host/sim/record.sh <output dir> [images]   -> <output dir>/host_script.txt
# The executable lives in $TEMP/snn_host and is rebuilt only when a source changed: Windows
# Smart App Control judges each new binary, so reusing an accepted one avoids needless blocks.
set -eu
cd "$(dirname "$0")/../../.."
OUT="$1"; IMAGES="${2:-3}"
BIN_DIR="${TEMP:-/tmp}/snn_host"; mkdir -p "$BIN_DIR"
EXE="$BIN_DIR/snn_host_record.exe"
SOURCES="sw/snn_host/snn_host.c sw/snn_host/snn_host.h sw/snn_host/sim/snn_host_record.c"
if [[ ! -f "$EXE" ]] || [[ -n "$(find $SOURCES -newer "$EXE")" ]]; then
  /c/msys64/usr/bin/bash.exe -lc "export PATH=/ucrt64/bin:\$PATH; cd '$(pwd)' && gcc -std=c11 -O2 -Wall -Wextra -Wpedantic -Werror -static \
      -o \"\$(cygpath -u '$EXE')\" sw/snn_host/snn_host.c sw/snn_host/sim/snn_host_record.c"
fi
"$EXE" snn/SNNTB/mnist_vectors_three "$OUT/host_script.txt" "$IMAGES" 3
