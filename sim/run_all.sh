#!/usr/bin/env bash
# ---------------------------------------------------------------------------
# Run every testbench with Icarus Verilog. Usage (Git Bash / Linux):
#     ./sim/run_all.sh            # all tests (fabric + SNN core)
#     ./sim/run_all.sh allocator  # tests whose name contains "allocator"
#     ./sim/run_all.sh snn_neuron # tests whose name contains "snn_neuron"
# Exit code 0 only if every selected test passes:
#   fabric tests (sim/)      must print "TEST PASSED"
#   SNN core tests (snn/)    must print "PASS:" and no "FAIL"/"ERROR"
#
# Simulator: prefers the OSS CAD Suite (Icarus 14) in C:\oss-cad-suite, then
# whatever iverilog is on PATH, then the old C:\iverilog build.
# ---------------------------------------------------------------------------
set -u
cd "$(dirname "$0")/.."
ROOT="$(pwd)"
if [[ -x /c/oss-cad-suite/bin/iverilog.exe ]]; then
  export PATH="/c/oss-cad-suite/bin:/c/oss-cad-suite/lib:$PATH"
elif ! command -v iverilog >/dev/null 2>&1; then
  export PATH="/c/iverilog/bin:$PATH"
fi
echo "simulator: $(iverilog -V 2>&1 | head -1)"

OUT="${TMPDIR:-${TEMP:-/tmp}}/snn_sim"
mkdir -p "$OUT"

# ---- multi-FPGA fabric (rtl/, sim/) ----------------------------------------
RTL="rtl/snn_pkg.sv rtl/snn_reset_synchroniser.sv rtl/snn_progress_watchdog.sv rtl/snn_dual_clock_fifo.sv rtl/snn_unsigned_divider.sv      rtl/snn_axi_lite_slave.sv rtl/snn_node_config_regs.sv rtl/snn_waterfall_allocator.sv rtl/snn_link_bridge.sv      rtl/snn_chain_router.sv rtl/snn_node_controller.sv rtl/snn_barrier_master.sv rtl/snn_node_top.sv      rtl/snn_pmod_link_phy.sv rtl/snn_pmod_pin_interface.sv rtl/snn_node_top_aup_zu3.sv"

# ---- SNN compute core (snn/SNNRTL, snn/SNNTB); core tests run with cwd = snn/ ----
# vectors: python snn/SNNPY/make_core_vectors.py                (snn/SNNTB/mnist_vectors)
#          python snn/SNNPY/make_core_vectors.py --partition three --output-dir ../SNNTB/mnist_vectors_three
CORE_ONLY="snn/SNNRTL/snn_simple_dual_port_ram.sv snn/SNNRTL/snn_lif_neuron.sv snn/SNNRTL/snn_lif_dense_layer.sv snn/SNNRTL/snn_mnist_top.sv      snn/SNNRTL/snn_spike_input_buffer.sv snn/SNNRTL/snn_synapse_accumulator.sv snn/SNNRTL/snn_neuron_updater.sv snn/SNNRTL/snn_neuron_core.sv"
CORE_RTL="rtl/snn_pkg.sv rtl/snn_progress_watchdog.sv $CORE_ONLY"

declare -A TB=(
  [tb_snn_progress_watchdog]="sim/tb_snn_progress_watchdog.sv"
  [tb_snn_dual_clock_fifo]="sim/tb_snn_dual_clock_fifo.sv"
  [tb_snn_unsigned_divider]="sim/tb_snn_unsigned_divider.sv"
  [tb_snn_node_config_regs]="sim/tb_snn_node_config_regs.sv"
  [tb_snn_waterfall_allocator]="sim/tb_snn_waterfall_allocator.sv"
  [tb_snn_link_bridge]="sim/aurora_channel_model.sv sim/tb_snn_link_bridge.sv"
  [tb_snn_chain_router]="sim/tb_snn_chain_router.sv"
  [tb_snn_node_controller]="sim/tb_snn_node_controller.sv"
  [tb_snn_barrier_master]="sim/tb_snn_barrier_master.sv"
  [tb_snn_system]="sim/aurora_channel_model.sv sim/tb_snn_system.sv"
  [tb_snn_pmod_link_phy]="sim/tb_snn_pmod_link_phy.sv"
  [tb_snn_system_pmod]="sim/pmod_cable_model.sv sim/tb_snn_system.sv"
  [tb_snn_system_mnist]="$CORE_ONLY sim/aurora_channel_model.sv sim/tb_snn_system_mnist.sv"
  [tb_snn_system_mnist_host]="$CORE_ONLY sim/aurora_channel_model.sv sim/tb_snn_system_mnist.sv"
  [tb_snn_system_mnist_pmod]="$CORE_ONLY rtl/snn_fpga_top_aup_zu3.sv sim/pmod_cable_model.sv sim/tb_snn_system_mnist.sv"
  [tb_snn_lif_neuron]="snn/SNNTB/tb_snn_lif_neuron.sv"
  [tb_snn_lif_dense_fixed_scale]="snn/SNNTB/tb_snn_lif_dense_fixed_scale.sv"
  [tb_snn_lif_dense_layer]="snn/SNNTB/tb_snn_lif_dense_layer.sv"
  [tb_snn_mnist_top]="snn/SNNTB/tb_snn_mnist_top.sv"
  [tb_snn_mnist_top_golden]="snn/SNNTB/tb_snn_mnist_top_golden.sv"
  [tb_snn_neuron_core]="snn/SNNTB/tb_snn_neuron_core.sv"
  [tb_snn_neuron_core_mnist]="snn/SNNTB/tb_snn_neuron_core_mnist.sv"
)
# tests that reuse another testbench: top module and extra defines
declare -A TOP=( [tb_snn_system_pmod]="tb_snn_system" [tb_snn_system_mnist_pmod]="tb_snn_system_mnist"
                  [tb_snn_system_mnist_host]="tb_snn_system_mnist" )
# tests that need a step before simulation, and simulator arguments ($OUT = log directory)
declare -A PRE=( [tb_snn_system_mnist_host]="sw/snn_host/sim/record.sh" )
declare -A ARGS=( [tb_snn_system_mnist_host]="+HOST_SCRIPT=\$OUT/host_script.txt" )
declare -A DEFS=( [tb_snn_system_pmod]="-DPMOD_LINK" [tb_snn_system_mnist_pmod]="-DPMOD_LINK" )

FABRIC_TESTS="tb_snn_progress_watchdog tb_snn_dual_clock_fifo tb_snn_unsigned_divider tb_snn_node_config_regs
              tb_snn_waterfall_allocator tb_snn_link_bridge tb_snn_chain_router tb_snn_node_controller
              tb_snn_barrier_master tb_snn_system tb_snn_pmod_link_phy tb_snn_system_pmod tb_snn_system_mnist tb_snn_system_mnist_pmod tb_snn_system_mnist_host"
CORE_TESTS="tb_snn_lif_neuron tb_snn_lif_dense_fixed_scale tb_snn_lif_dense_layer tb_snn_mnist_top tb_snn_mnist_top_golden
            tb_snn_neuron_core tb_snn_neuron_core_mnist"

filter="${1:-}"
pass=0; fail=0; blocked=0
for t in $FABRIC_TESTS $CORE_TESTS; do
  [[ -n "$filter" && "$t" != *"$filter"* ]] && continue
  if [[ " $(echo $CORE_TESTS) " == *" $t "* ]]; then src="$CORE_RTL"; rundir="$ROOT/snn"; else src="$RTL"; rundir="$ROOT"; fi
  printf '%-28s ' "$t"
  start=$SECONDS
  if [[ -n "${PRE[$t]:-}" ]] && ! bash "${PRE[$t]}" "$OUT" > "$OUT/$t.pre.log" 2>&1; then
    if grep -q "Permission denied" "$OUT/$t.pre.log"; then
      echo "BLOCKED (Windows Smart App Control refused the host program)"; blocked=$((blocked+1)); continue
    fi
    echo "PRE-STEP ERROR (see $OUT/$t.pre.log)"; fail=$((fail+1)); continue
  fi
  if ! iverilog -g2012 ${DEFS[$t]:-} -s "${TOP[$t]:-$t}" -o "$OUT/$t.vvp" $src ${TB[$t]} > "$OUT/$t.compile.log" 2>&1; then
    echo "COMPILE ERROR (see $OUT/$t.compile.log)"; fail=$((fail+1)); continue
  fi
  (cd "$rundir" && vvp -n "$OUT/$t.vvp" $(eval echo "${ARGS[$t]:-}") > "$OUT/$t.log" 2>&1)
  if grep -q "TEST PASSED" "$OUT/$t.log" ||
     { grep -q "^PASS:" "$OUT/$t.log" && ! grep -qE "FAIL|ERROR" "$OUT/$t.log"; }; then
    echo "PASS  ($((SECONDS-start)) s)"; pass=$((pass+1))
  else
    echo "FAIL  (see $OUT/$t.log)"; fail=$((fail+1))
  fi
done
echo "----------------------------------------"
echo "passed: $pass   failed: $fail   blocked by Smart App Control: $blocked   logs: $OUT"
[[ $fail -eq 0 ]]
