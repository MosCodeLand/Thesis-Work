# RTL Coding Style

Every RTL module in `rtl/` and `snn/SNNRTL/` follows these rules (testbench
helper modules too, for the port names). The goal: open any file and
recognise what each module, signal and block does at a glance, and get
complete TerosHDL documentation for free.

## 1. Names

### 1.1 Modules and files
One module per file; the file name is the module name. Names say what the
block *is*:

| Module | What it is |
|---|---|
| `snn_pkg` | shared types, packet format, opcodes |
| `snn_progress_watchdog` | "no progress for N cycles" detector |
| `snn_reset_synchroniser` | brings a reset level into a clock domain (synchronous, powers up in reset) |
| `snn_dual_clock_fifo` | asynchronous (two-clock) FIFO |
| `snn_unsigned_divider` | serial unsigned divider |
| `snn_axi_lite_slave` | AXI4-Lite slave front end (register read/write handshakes) |
| `snn_link_bridge` | AXI-Stream <-> link PHY bridge (clock crossing, credits, recovery); works with the Aurora IP or the Pmod PHY |
| `snn_chain_router` | 3-port router: link A, link B, local |
| `snn_node_controller` | per-FPGA protocol engine (enumeration, weights, load ack, timesteps) |
| `snn_barrier_master` | master's load/run barrier, AXI-Lite to the A53 |
| `snn_node_config_regs` | per-FPGA config/status registers + watchdog supervisor |
| `snn_waterfall_allocator` | waterfall neuron allocator (reference RTL) |
| `snn_node_top` | one complete FPGA, Aurora user interface on both links |
| `snn_node_top_aup_zu3` | one complete AUP-ZU3 FPGA (node top + 2 Pmod PHYs) |
| `snn_pmod_link_phy` | "Aurora over Pmod": 64B/66B on 3 wires + forwarded clock |
| `snn_pmod_pin_interface` | Pmod row roles, clock forwarding, drive guard |
| `snn_simple_dual_port_ram` | block RAM: one write port, one registered read port |
| `snn_lif_neuron` | one LIF update (combinational arithmetic) |
| `snn_lif_dense_layer` / `snn_mnist_top` | single-FPGA serial reference network |
| `snn_neuron_core` | event-driven fabric neuron core (top of the next three) |
| `snn_spike_input_buffer` | whole-frame spike buffer, bank tags, abort roll-back |
| `snn_synapse_accumulator` | spike -> weight row -> accumulator banks |
| `snn_neuron_updater` | timestep: LIF over all neurons, spike frames out |

Testbenches are `tb_<module>` in `sim/tb_<module>.sv` (fabric) or
`snn/SNNTB/tb_<module>.sv` (neuron core).

### 1.2 Ports: direction prefix
Every port starts with its direction so a reader sees at a glance what goes
in and what comes out: **`i_` input, `o_` output, `io_` inout**:
`i_clk`, `i_rst`, `i_rst_n`, `o_core_tick_pulse`, `i_s_axi_cfg_awvalid`,
`o_link_up`. The other suffixes (`_n`, `_pulse`, ...) stay at the end.
Internal signals never carry `i_`/`o_`. (Vivado's AXI interface
auto-inference expects the bare AXI names; give top-level AXI ports
`X_INTERFACE_INFO` attributes when packaging, rather than dropping the prefix.)
`scripts/port_suffix_rename.py` adds `_i`/`_o` suffixes to unmarked ports and
`scripts/port_prefix_convert.py` then turns them into prefixes.

### 1.3 Signals
- `lower_snake_case`, whole words. Allowed abbreviations only:
  `clk rst tx rx id crc fifo axi axis phy irq ack ptr addr cfg max min num`.
  Everything else is spelled out (`watchdog`, not `wd`; `count`, not `cnt`).
- Standard bus names stay standard: `s_axis_tdata`, `m_axis_tvalid`,
  `s_axi_awaddr`, ... (anyone who knows AXI recognises them).
- Suffixes:

| Suffix | Meaning |
|---|---|
| `_clk` | clock |
| `_rst` | synchronous reset, active high (there are no asynchronous resets) |
| `_n` | active low |
| `_state`, `_next_state` | FSM current / next state |
| `_reg` | a flip-flop that drives an output port (output = `_reg` in the final assigns) |
| `_count` | counter |
| `_pulse` | one-cycle pulse |
| `_toggle` | toggles once per event (for clock-domain crossing) |
| `_sync` | synchroniser chain |
| `_valid`, `_ready`, `_last`, `_data` | handshake / stream fields |

- FSM types: `<fsm>_state_e`; states `<FSM>_<STATE>` in upper case, e.g.
  `TX_IDLE`, `TX_SEND_FRAME`.
- Parameters and localparams: `UPPER_SNAKE_CASE`, descriptive
  (`WATCHDOG_CYCLES`, not `WD`).
- Instances: `u_<what it is>` (`u_link_a_bridge`, `u_tx_fifo`).
- Generate blocks: `g_<what>`. Named always blocks: `<what it does>`.

## 2. TerosHDL documentation comments
- Module header: a `//!` block directly above `module`, describing the
  block, its interfaces and its FSMs.
- **Every** port, parameter, signal and localparam has a `//!` comment on the
  same line saying what it is (and units / encoding where relevant).
- **Every** `always` block is named and has a `//!` comment on the line
  above saying what it does.
- Plain `//` comments are for section separators and inline notes.

## 3. Module layout (always in this order)

```systemverilog
//! <module description>
module snn_example #(
    parameter int SOME_LIMIT = 16                //! what it limits
)(
    // ---------------- I/O ----------------
    input  logic clk,                            //! system clock
    ...
);
    // ---------------- Signals ----------------
    typedef enum logic [1:0] {EX_RESET, EX_IDLE, EX_BUSY} example_state_e;  //! example FSM states
    (* fsm_safe_state = "reset_state" *)
    example_state_e example_state = EX_RESET;    //! current state (powers up in reset)
    example_state_e example_next_state;          //! next state (combinational)
    logic           example_in_reset;            //! FSM is in EX_RESET
    ...

    // ---------------- Assigns ----------------
    assign example_in_reset = (example_state == EX_RESET);
    assign ... ;                                 // simple combinational helpers

    // ---------------- FSM: example ----------------
    //! Next-state logic: stay by default; reset has priority, then the transitions
    always_comb begin : example_next_state_logic
        example_next_state = example_state;
        if (rst) example_next_state = EX_RESET;
        else case (example_state)
            EX_RESET:           example_next_state = EX_IDLE;   // leave reset once rst is low
            EX_IDLE: if (start) example_next_state = EX_BUSY;
            EX_BUSY: if (done)  example_next_state = EX_IDLE;
            default:            example_next_state = EX_RESET;  // self-healing
        endcase
    end

    //! State register (no reset branch: reset is a state)
    always_ff @(posedge clk) begin : example_state_register
        example_state <= example_next_state;
    end

    // ---------------- State outputs: <function 1> ----------------
    //! <what this block does>; cleared in EX_RESET
    always_ff @(posedge clk) begin : <function_1>
        if (example_in_reset) count <= '0;
        else ...
    end

    // ---------------- State outputs: <function 2> ----------------
    ...

    // ---------------- Outputs ----------------
    //! Output registers
    always_ff @(posedge clk) begin : output_registers
        busy_reg <= (example_next_state == EX_BUSY);
    end

    // ---------------- Final assigns ----------------
    assign busy = busy_reg;
endmodule
```

Rules:
- **Two-process FSMs:** `always_comb` next-state logic that starts with
  `next_state = state`, then reset, then the transitions; a separate state
  register with no reset branch.
- **Synchronous resets only.** No `posedge rst` in any sensitivity list.
- **Reset is a state.** Every FSM has a `<FSM>_RESET` state (first enum
  member, encoding 0, also the declaration initial value). `rst` only
  appears in next-state logic: while it is high the FSM sits in RESET.
  Every other register is cleared *because its FSM is in RESET*
  (`if (x_in_reset) ...`), never by `if (rst)` directly. A clock domain
  with registers but no real FSM gets a two-state `<NAME>_RESET / <NAME>_RUN`
  FSM. Illegal encodings go to RESET. Consequence: registers clear one
  clock after `rst` rises and stay clear one clock after it falls; hold
  `rst` for at least 3 cycles.
- **Reset ports.** Single-clock modules: `i_rst`, synchronous to `i_clk`.
  Multi-clock modules: `i_rst` is a level from any clock domain, brought into
  each domain by an `snn_reset_synchroniser` (`u_<domain>_reset_synchroniser`
  -> `<domain>_rst`). The synchroniser powers up in reset, so a domain
  whose clock starts late still gets a reset on its first edges.
- **State outputs are grouped by function** (counters, frame output,
  credit tracking, ...), one named block per function.
- **Outputs come from flip-flops** (`_reg`) wherever the interface timing
  allows. A combinational output is allowed only where a protocol needs it
  in the same cycle (e.g. a `tready` that must follow FIFO space); it then
  lives in "Final assigns" with a comment saying why.
- **Self-healing FSMs:** every state register has
  `(* fsm_safe_state = "reset_state" *)` and every `case` has a `default`
  back to the safe state. Every state that waits on something outside the
  module has a `snn_progress_watchdog`.

## 4. Simulators

`sim/run_all.sh` runs every test with **Icarus Verilog 14** (OSS CAD Suite in
`C:\oss-cad-suite`, falls back to the old `C:\iverilog`).
`sim/run_verilator.sh` runs the same tests with **Verilator 5** (MSYS2 UCRT64
in `C:\msys64`); `--lint` lints the RTL. On this PC Windows Smart App Control
blocks some freshly compiled Verilator models (reported as BLOCKED).

Code must compile with `iverilog -g2012` (Icarus 14) and Verilator. Icarus 14
still does not support: `inside`, concurrent assertions (`property`,
`assert property`), `parameter string` overrides passed to a child instance
(use an untyped `parameter X = "..."`), queues as task arguments, comparing or
`%p`-printing whole queues, `$readmemh` paths that differ per instance array
element. It needs an explicit cast for every int -> enum assignment, **including
a `?:` between two enum constants** (write `if/else` in next-state logic);
testbenches force an illegal FSM state with a part-select
(`force dut.x_state[2:0] = 3'h7;`). Interfaces/modports as ports, `'{...}`
patterns, queues and immediate `assert` now work. Still avoid reading
unpacked arrays inside `always_comb` (use `always_ff` or continuous assigns),
two variable indices `a[p][q]` (flatten), and function calls with loops
inside a busy `always_comb` (slow; can hang vvp).
"constant selects in always_* processes" warnings are harmless.
