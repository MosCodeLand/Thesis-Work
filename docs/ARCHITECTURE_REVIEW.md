# Multi-FPGA SNN Fabric — Architecture

Status: 2026-11-29 (revision 5: master in the middle of the chain; IDs sorted by distance from the master).

## 1. Decisions

| Topic | Decision |
|---|---|
| Target device | AMD Zynq UltraScale+ **XCZU3EG-2SFVC784E** |
| Topology | **Chain**, master in the middle (side A on its link A, side B on its link B); an end also works |
| Execution | Whole network loaded at once; spikes advance one layer per timestep (layer-by-layer pipeline) |
| Weights | **Loaded once** when a job is deployed; only spikes cross links at run time |
| Weight placement | A neuron's weights live on the FPGA that computes it; 70% fill limit is a capacity limit |
| Start condition | Hardware barrier: no timestep starts until every FPGA of the job has acknowledged its weights |
| Forwarding | Packets hop FPGA to FPGA until the one with the matching ID |
| IDs | Assigned by the master at start-up (enumeration), sorted by distance from the master and alternating between the sides (5 3 1 **0** 2 4); 0..N-1 without gaps; all daughters run the same bitstream |
| Master controller | On-chip Cortex-A53 (PS) |
| Results | Output spikes delivered to the host (A53 memory via DMA) |
| Board | RealDigital **AUP-ZU3** (no transceivers): links run "Aurora over Pmod" on Pmod JA / JB. Boards with transceivers keep the Aurora IP |

## 2. Blocks

| Block | File | Test |
|---|---|---|
| Shared types, packet format, control opcodes | `rtl/snn_pkg.sv` | all |
| Dual-clock FIFO | `rtl/snn_dual_clock_fifo.sv` | `tb_snn_dual_clock_fifo` |
| Link bridge (CDC + credit flow control + link-loss recovery) | `rtl/snn_link_bridge.sv` | `tb_snn_link_bridge` |
| **Chain router / forwarding** | `rtl/snn_chain_router.sv` | `tb_snn_chain_router` |
| **Node protocol engine** (enumeration, weight writes, load ack, ticks) | `rtl/snn_node_controller.sv` | `tb_snn_node_controller` |
| **Barrier controller** (master, AXI-Lite to A53) | `rtl/snn_barrier_master.sv` | `tb_snn_barrier_master` |
| Node config/status registers + watchdog supervisor | `rtl/snn_node_config_regs.sv` | `tb_snn_node_config_regs` |
| AXI-Lite front end | `rtl/snn_axi_lite_slave.sv` | via cfg / barrier tests |
| Progress watchdog | `rtl/snn_progress_watchdog.sv` | `tb_snn_progress_watchdog` |
| **One FPGA, fully wired** | `rtl/snn_node_top.sv` | `tb_snn_system` (6 FPGAs) |
| Waterfall allocator (reference) | `rtl/snn_waterfall_allocator.sv`, `rtl/snn_unsigned_divider.sv` | `tb_snn_waterfall_allocator`, `tb_snn_unsigned_divider` |
| Aurora IP script (boards with transceivers) | `scripts/gen_aurora_ip.tcl` | — |
| **Pmod PHY**: 64B/66B blocks on 3 wires + forwarded clock, Aurora user interface | `rtl/snn_pmod_link_phy.sv` | `tb_snn_pmod_link_phy` |
| **Pmod pin layer**: row roles, forwarded clock, drive guard | `rtl/snn_pmod_pin_interface.sv` | `tb_snn_pmod_link_phy` |
| **AUP-ZU3 node** (`snn_node_top` + 2 Pmod PHYs) | `rtl/snn_node_top_aup_zu3.sv` | `tb_snn_system_pmod` (6 FPGAs) |
| AUP-ZU3 pins / clocks | `constraints/aup_zu3_pmod.xdc` | — |

Run everything: `./sim/run_all.sh` (Icarus Verilog, `-g2012`). 12/12 pass.
`tb_snn_system_pmod` is the full 6-FPGA system test compiled with
`-DPMOD_LINK`: same scenario and faults, on AUP-ZU3 nodes and Pmod cables.

The system test runs six complete FPGAs with independent clocks, the master
in the middle (layout 5 3 1 **0** 2 4, so the farthest board is 3 hops away).
The last cable is reversed to prove direction detection. Slow weight memory on the far
FPGA proves the load barrier. All-to-all spikes, host input injection, and a
second concurrent job are covered. Sabotaging each key mechanism makes it
fail: barrier advancing early, LOAD_ACK not waiting for memory, DONE sent
before the core's spikes, and swapped routing direction.

### One FPGA

```
     link A (to/from neighbour)        link B
             |                            |
      snn_link_bridge             snn_link_bridge
              \                          /
               +--- snn_chain_router ---+       forwards by ID, broadcasts,
                           |                    hop-local for enumeration
                  snn_node_controller ---- snn_node_config_regs  (AXI-Lite)
                    /     |      |     \
          neuron core  weight   host DMA   snn_barrier_master  (master only,
          spikes+tick  memory   (master)   AXI-Lite to the A53)
```

### Start-up: IDs (no DIP switches, one daughter bitstream)
The master may sit anywhere in the chain. Its link A leads to **side A**,
its link B to **side B**.
1. Master is ID 0 from reset. After a link has been up for
   `AUTO_ENUMERATION_DELAY_CYCLES` cycles (or the A53 pulses `enumeration_start`), it sends
   `ENUM(side A, position 1)` out of link A (or starts with side B if link A is down).
2. Each FPGA records its side and position, the link it arrived on as
   **upstream** (cables may be plugged either way round), takes the
   provisional ID `NODE_PENDING` (0xFE), and forwards `ENUM(position+1)` out
   of its other link.
3. The last FPGA of the side sends `ENUM_DONE(side, count)` to the master.
   The master then enumerates side B the same way.
4. The master broadcasts `SET_NUM(side_a_count, side_b_count)`. Every FPGA
   derives the total and its final ID from {side, position}
   (`snn_pkg::node_id_at`): positions 1..min(a,b) alternate, side A odd and
   side B even; the longer side then continues with consecutive IDs.

```
  3 + 2 boards:   [5] [3] [1] (0) [2] [4]
  4 + 1 boards:   [5] [4] [3] [1] (0) [2]
  0 + 3 boards:   (0) [1] [2] [3]            master at an end
```

IDs are therefore sorted by distance from the master and always 0..N-1, so
the waterfall allocator (which fills IDs in order) fills the boards nearest
the master first. The layout is readable in `CHAIN_LAYOUT` (0x54) of every
node's config registers. Limit: 253 daughters (0xFE / 0xFF are reserved).

### Routing
Every node knows `side_a_count` / `side_b_count`, so the side of any ID is a
couple of comparisons (`snn_pkg::side_of_node`), and IDs grow outward on each
side:
- `dst` = 0xFF: broadcast (local + every other link); `dst` = own ID: local.
- **Master:** link A if `dst` is on side A, else link B.
- **Daughter:** downstream if `dst` is on its own side and greater than its
  ID; otherwise upstream (towards the master: the master itself, the other
  side, or a board closer in).

Traffic between the two sides passes through the master's router (accepted
trade-off: lowest hop count from the master). Undeliverable packets are
dropped and counted (`route_dropped_frame_count`), never left blocking.

### Job flow (what the A53 software does)
1. Write `JOB_ID`, `NODES_IN_JOB`, `NUM_TIMESTEPS` to the barrier, then `CTRL.arm_load`.
2. DMA to each FPGA of the job: `JOB_ASSIGN` → `PKT_WR` weight frames → `LOAD_END`.
3. Each FPGA answers `LOAD_ACK` only after its weight memory reports every
   write committed (`weight_memory_idle`). `STATUS.loaded` rises when all have answered.
   **`CTRL.start` before that is refused** (`err_start_early`).
4. `CTRL.start`: the barrier broadcasts `TICK(t)`. Each FPGA in the job ticks
   its core. The core sends its spikes, then raises `core_tick_done`; the
   FPGA sends `DONE(t)`. After all `DONE(t)`, the barrier sends `TICK(t+1)`.
5. Output-layer spikes are sent as `PKT_OUT` to ID 0 and land in A53 memory
   through the host DMA stream. `STATUS.finished` + irq at the end.
6. Weights stay resident: `CTRL.start` again runs again with no reload.
   **Step mode** pauses after every timestep so the A53 can inject input spikes.

**Why the barrier is correct without per-spike acknowledgements:** links and
the router keep order, each FPGA sends `DONE(t)` behind its last spike of
*t*, and a chain (master in the middle or not) has exactly one path between any two FPGAs. By the time the
master holds every `DONE(t)`, every spike of *t* is already ahead of
`TICK(t+1)` on every path. The system test checks this on every spike.

### Robustness: explicit FSMs, self-healing, watchdogs

**Every control path is an explicit enum FSM** with
`(* fsm_safe_state = "reset_state" *)` on the state register and a `default`
branch back to the safe state. **Resets are fully synchronous and reset is a
state:** every FSM has a `<FSM>_RESET` state (encoding 0, also its power-up
value) where it sits while `rst` is high, and every register is cleared
because its FSM is in RESET. Illegal encodings go to RESET, then idle.
Multi-clock blocks bring `rst` into each clock domain with
`snn_reset_synchroniser` (powers up in reset). Both matter: Vivado treats `default` as
unreachable and removes it, so the attribute is what makes synthesis build
real recovery logic for a corrupted state (e.g. an SEU). After synthesis,
check the "FSM encoding" table in the report: every FSM below should be
listed with a safe state. The router's per-port states are an array; if
Vivado does not extract them as FSMs, split them into three registers.

| Block | FSM(s) | Watchdog: what is watched | Recovery |
|---|---|---|---|
| `snn_link_bridge` | TX (`TX_RESET/LINK_DOWN/IDLE/SEND_CREDIT/SEND_FRAME/FLUSH_FRAME`), RX (`RX_RESET/IDLE/IN_FRAME/WRITE_TERMINATOR`), per-domain `USER_RESET/RUN`, `SYS_RESET/RUN` | TX: nothing accepted while data/credit waiting (lost credits, stuck PHY). RX: stuck mid-frame | RX closes the frame with a terminator. Both request a **link reset** (`link_*_reset_request` → PHY), which rebuilds credits on both ends |
| `snn_chain_router` | one per input (`ROUTER_INPUT_RESET/IDLE/FORWARD/ABORT/DISCARD`) | sender silent mid-frame | terminator (tlast+tuser) on every output, rest of the dead frame discarded; orphaned outputs auto-released |
| `snn_node_controller` | RX, TX-merge, timestep (`TICK_*`), enumeration (`ENUMERATION_*`), each with its own `*_RESET` | RX: core/host/memory stops accepting. TX: core/host stalls mid-frame. Timestep: `core_tick_done` never comes. Enum: `ENUM_DONE` never returns | drop + owed terminator, LOAD_ACK with error flag; terminator to network; DONE with error flag; enumeration retry. Also re-enumerates on any link change / `TOPO_CHANGE` |
| `snn_barrier_master` | `BARRIER_RESET/IDLE/LOADING/SEND_TICK/WAIT_DONE/PAUSED` | no progress for `TIMEOUT` cycles; `DONE` frame counts (sent vs received) | `err_timeout`, back to idle (an illegal state resets the barrier and sets `err_unexpected`); node error flags → `err_node_fail` / `err_load_bad` with `FAIL_SRC`; count mismatch → `err_frame_loss`, run stopped (§4.2) |
| `snn_waterfall_allocator` | `ALLOC_RESET/IDLE/EVALUATE_NODE/WAIT_DIVIDER/TAKE_NEURONS/EMIT_ASSIGNMENT/RELEASE_SCAN` | divider or assignment consumer stuck | **rolls back** every claim of the job, reports `watchdog_abort` |
| `snn_axi_lite_slave` | write (`WRITE_RESET/IDLE/GOT_ADDR/GOT_DATA/EXECUTE/RESPONSE`), read (`READ_RESET/IDLE/RESPONSE`) | none on purpose: AXI forbids dropping a response | illegal state → reset → idle |
| `snn_unsigned_divider` | `DIVIDER_RESET/IDLE/RUN` | bounded by its counter; out-of-range counter ends the run | — |

Small blocks without real control flow (FIFO sides, watchdog counter,
config registers, allocator node table, the AUP-ZU3 top's link_clk logic)
have a two-state `*_RESET / *_RUN` FSM so they also sit in RESET while reset
is held. The Pmod PHY's FSMs (`LINK_RESET/RETRAIN/WAIT_PEER/UP`, TX,
decoder, lock, drive guard) are described in §4.1.

**Errors travel with the data.** A frame that is cut short (link loss or
watchdog) ends with `tuser=1` on its last beat. On the wire this is carried
as `tkeep = ERROR_TKEEP` on that beat, so an aborted frame stays marked across
every hop until whoever consumes it discards it.

**Watchdog supervisor.** Every expiry is reported to the FPGA's
`snn_node_config_regs`: `WDOG_EVENTS` (0x48, sticky per source, W1C), `WDOG_COUNT`
(0x4C), `WDOG_IRQ_EN` (0x50) → `irq`. Sources: 0/1 link A/B, 2 router,
3 controller RX, 4 controller TX, 5 core timestep, 6 enumeration,
7 control queue, 8 barrier, 9/10 Pmod PHY A/B (AUP-ZU3 build only).

**Limits are layered** so the innermost watchdog fires first and the outer
ones are a safety net: `ROUTER_WATCHDOG_CYCLES < CONTROLLER_WATCHDOG_CYCLES <
LINK_WATCHDOG_CYCLES`, `TICK_WATCHDOG_CYCLES` above the slowest legal
timestep, barrier `TIMEOUT` above `TICK_WATCHDOG_CYCLES`
(then the master learns *which* FPGA failed via `FAIL_SRC` rather than just
"timeout"). All are `snn_node_top` parameters; the barrier timeout is a
register.

**Verified by fault injection:** every testbench forces FSMs into illegal
states and stalls every watched dependency. The system test also hangs a
core and glitches a cable mid-run; the system reports the failing FPGA,
re-enumerates itself, and the A53 model reruns cleanly with weights still
loaded. Disabling a watchdog makes the matching test fail.

### Neuron-core contract (what a drop-in core must do)
* `core_in` (AXIS): spike frames, header included (`src`, `arg` = timestep).
  Must always eventually accept (buffer spikes for the next timestep).
  A frame whose last beat has `core_in_tuser=1` was aborted: discard it.
* `core_out` (AXIS): spike frames to other FPGAs (`PKT_SPIKE`, dst = FPGA ID)
  and outputs to the host (`PKT_OUT`, dst = 0).
* `core_tick_pulse` / `core_tick_timestep`: start timestep. `core_tick_done`: pulse
  **after the tlast handshake of the last frame for that timestep**.
* `weight_write_*`: weight memory write port (byte address, 64-bit data,
  `weight_memory_idle`).

### The neuron core: `snn/SNNRTL/snn_neuron_core.sv`
Implements the contract above (ports carry the `i_`/`o_` prefixes).

* **Configuration over PKT_WR.** Registers (neuron ID range, LIF threshold /
  beta, frame destinations, a projection table), per-neuron parameters (bias,
  input scale, output flag) and weights share one memory map
  (`snn_pkg`: `CORE_REGION_*`, `CORE_REG_*`). Weights are laid out **by source
  neuron**: a spike reads one contiguous row.
* **Event driven.** `snn_spike_input_buffer` stores whole frames and commits
  them on a clean `tlast` (aborted frames roll back). `snn_synapse_accumulator`
  walks each spike's weight row into an accumulator bank, one synapse per
  clock, with read-after-write forwarding. Spikes of timestep t go to bank
  (t+1) mod 2, so the core keeps accepting input while it computes t (input
  never waits on output: no cross-FPGA deadlock).
* **Timestep.** `snn_neuron_updater` waits until the bank of t and the
  persistent bank are drained, runs the LIF update over every local neuron (one
  per clock), then sends `PKT_SPIKE` (normal) and `PKT_OUT` (output neurons)
  frames, up to 510 spikes each, and pulses `core_tick_done` after the last tlast.
* **Layer per timestep.** Layer L at timestep t sees layer L-1's spikes of
  t-1. On MNIST (10 000 test images) this gives 96.40 % against 96.34 % for
  same-timestep evaluation: no accuracy cost.
* **Persistent input** (`header.flags[FLAG_PERSISTENT]`): a static input
  (an image) is sent once per inference and added every timestep.
* **Clear** (`CORE_REG_CONTROL`): membranes and accumulators to zero; it
  discards every spike received before it, spikes sent after it are kept
  (input is frozen from the request until the sweep has run). A clear that
  arrives during a timestep lets that timestep finish and clears right after.
  Between images the host sends clear, then the persistent input, then
  `CTRL.start`.
* **Input never waits on output:** persistent spikes may arrive at any time;
  only the bank being read or cleared is held back, never while the core
  waits on `core_out`.
* **Spike targets** (`CORE_REG_SPIKE_TARGETS`): a 64-bit node mask; the core
  sends one unicast copy of its spike frames to each node that hosts the next
  layer instead of broadcasting to every board (mask 0 = one frame to the
  `CORE_REG_DESTINATIONS` dst, e.g. broadcast). The vector generator sets it
  from the partition (3-board MNIST: hidden boards -> FPGA2 only).
* **Config checks:** a projection whose targets exceed the neuron count or
  whose weight rows exceed the weight memory is ignored and sets the sticky
  `o_config_error` (no silent wrap-around).
* **Stalls:** a beat offered on `core_out` is never withdrawn (AXI-Stream);
  a long stall is only reported (`o_send_watchdog_pulse`), recovery is the
  node controller's and the link watchdogs' job.
* **Board top:** `rtl/snn_fpga_top_aup_zu3.sv` = `snn_node_top_aup_zu3` +
  `snn_neuron_core`, the module the Vivado block design instantiates;
  `tb_snn_system_mnist_pmod` runs MNIST on three of them over Pmod cables.
  Yosys estimate (`scripts/synth_estimate.sh`, master): ~8 500 LUT (12 %),
  ~5 350 FF, 140 BRAM36 (65 %, 128 of them weights), 10 DSP. BRAM is the
  limit; the 70 % rule leaves ~11 BRAM36, so a bigger weight memory needs the
  PS DDR (section 3).
* Verified bit-exact against the Python golden model: one core
  (`tb_snn_neuron_core_mnist`) and MNIST split over three FPGAs
  (`tb_snn_system_mnist`).

---

## 3. Where to store everything on the XCZU3EG

XCZU3EG resources relevant here: **216 BRAM36 (~7.6 Mbit)**, **no UltraRAM**,
plus the PS DDR4 (size depends on the board), reachable from the PL
through the S_AXI_HP ports.

| Data | Store in | Notes |
|---|---|---|
| Neuron state (membrane, refractory) | BRAM / LUTRAM | touched every timestep, must be on-chip |
| Weights | **BRAM first**, overflow to **PS DDR4 via S_AXI_HP** | lay weights out by source neuron so each spike reads one burst |
| Link FIFOs | BRAM | ~1 BRAM36 per FIFO, 2 per link → 4 for 2 links |
| Spike queues, fan-out tables | BRAM | small |
| Model image (all weights for all jobs) | A53 DDR4 (loaded from SD/QSPI at boot) | source copy, read once per deploy |
| Output spikes | A53 DDR4 via host DMA | |
| Bitstream, model files | SD / QSPI | never in the run-time path |

70% rule: applies to each FPGA's weight memory. The other 30% is spike
queues, tables, link buffers and headroom. It's a register (`MEM_THRESH`).

Rough capacity per XCZU3EG, if ~5 Mbit of BRAM is left for weights:
0.7 × 5 Mbit / 8 bit ≈ 440k weights, so ≈ 860 neurons at fan-in 512. Beyond
that, use PS DDR4 for weights (much larger, but shared with the A53 and
burst-oriented).

---

## 4. Open issues (brutal)

### 4.1 No transceivers on the XCZU3EG: "Aurora over Pmod" (built, simulated)
ZU2/ZU3 devices have **0 GTH transceivers**, and on the AUP-ZU3 the only PL
pins free for links are the Pmod+ header and the Raspberry Pi header (3.3 V
HD banks, no LVDS; the 1.2 V HP banks go to LEDs, switches and the camera).
Decision: keep the Aurora interface everywhere and add a board-only PHY.

- **`snn_pmod_link_phy`** speaks real 64B/66B: 2-bit sync header, scrambled
  payload, block lock with slip, IDLE/FILL/END control blocks. It presents
  the Aurora framing user interface, so `snn_link_bridge` and everything
  above it are unchanged. Boards with transceivers keep the Aurora IP.
- Each 8-pin Pmod carries **3 data wires plus a forwarded clock per
  direction**; 66 / 3 = 22 clocks per block. Pmod JA = link A,
  Pmod JB = link B, one straight 2x6 cable from JB to the next board's JA.
- **Added because a bare bus has no line coding:** a CRC-32 over every
  frame (and its tkeep). A bad CRC, bad header or unexpected block closes
  the frame with the bridge's ERR marker. Tested: hundreds of injected bit
  errors, zero corrupt frames accepted.
- **Link bring-up handshake** (status 0/1/2, sent three times per control
  block). Any fault on one end forces both ends down, so both bridges
  rebuild credits. The "alive" watchdog catches a pulled cable; the
  training watchdog catches a stuck handshake. PHY events reach
  WDOG_EVENTS bits 9/10.
- **Drive guard:** a port never drives a wire the other end is already
  driving. A wrong cable or role switch leaves the link down, never
  contending. SW0/SW1 swap roles for JA-JA / JB-JB cabling.

**Brutal part: bandwidth.** At 50 MHz: 3 x 50 Mb/s = 150 Mb/s raw;
measured 94% of the block rate as 64-bit beats, i.e. **~17 MB/s per
direction**, ~60x below a single Aurora lane.
- Spikes: 20 KB per timestep (100k neurons, 5% activity) is ~1.2 ms if it
  all crosses one link. Pack many spike IDs per packet before scaling up.
- Weights: ~6 s per 100 MB at load time (hops pipeline, so not per hop).
- Upgrades, in order of effort: DDR on the data wires (x2); the 6 JAB
  centre pins of the Pmod+ header (DATA_LANES = 6, x2, needs a custom cable);
  the Raspberry Pi header as a wider second link.

Must still be checked on hardware / in Vivado: signal integrity of the
ribbon at 50 MHz, whether the clock pins are HDGC-capable (else
CLOCK_DEDICATED_ROUTE FALSE, already in the XDC), and the timing report.

### 4.2 Lost packets stop a run instead of corrupting it — retry is software's job
Hardware detects and reports: a lost `DONE` → barrier timeout; a lost
`LOAD_ACK` → load timeout; an aborted weight frame → `LOAD_ACK` error flag;
a hung core → `DONE` error flag + `FAIL_SRC`; a spike or output frame lost
*whole* (e.g. inside a link re-init) or cut anywhere → `err_frame_loss`.

**Lost-frame check (frame counts in `DONE`).**
* The sending node controller marks every `PKT_SPIKE` / `PKT_OUT` frame its
  core sends with header flag `FLAG_COUNTED` (bit 2) and clears it on host DMA
  frames. Only marked frames are counted, so host-injected input never
  confuses the check.
* `DONE(t)` gets a second payload beat: `[15:0]` counted spike frames
  delivered complete to the core between `TICK(t-1)` and `TICK(t)` (the
  spikes of *t-1*; nodes without a job do not count), `[31:16]` unicast and
  `[47:32]` broadcast spike frames sent in *t*, `[63:48]` `PKT_OUT` frames
  sent in *t*. The counters are 16 bits and wrap; the master sums the same way.
* When the last `DONE(t)` arrives (t ≥ 1), the barrier checks
  Σ received(t) = Σ unicast(t-1) + Σ broadcast(t-1) × `NODES_IN_JOB`. For the
  run so far it also checks `PKT_OUT` frames delivered to the host = sent. A
  frame is counted as sent when its header leaves and as received only when it
  arrives whole, so a cut frame is caught too.
* On a mismatch it sets `STATUS.err_frame_loss` (bit 13), stops the run with
  `CUR_T` = the failing timestep, and leaves `FRAME_CHECK` (0x34) and
  `OUT_FRAMES` (0x38) for diagnosis. `CTRL[9]` turns the check off.
* Not covered: spikes of the *last* timestep (no timestep uses them). Rules:
  every node that receives spike frames must be in the job, and with
  broadcast spikes every node that owns a job must be in this job.
* The barrier's ordering argument ("Job flow" above) is what makes the windows exact:
  at every node all spikes of *t-1* arrive before `TICK(t)`, and none of *t*.

**Software policy** (`sw/snn_host`): `snn_infer_static_retry` aborts,
clears the error and reruns the image (clear → input → run) after
`err_frame_loss` or a timeout, up to N attempts. Outputs of a failed attempt
are discarded through the HAL's `discard_output` hook. Tested end to end:
`tb_snn_system` F3 drops one whole spike frame on a cable mid-run; the run
stops with `err_frame_loss` and the rerun is clean.

### 4.3 Request/response deadlock risk (future remote reads)
`snn_node_controller` handles traffic strictly in order. If remote *reads* are
added (a response must be sent while input is blocked), two FPGAs can block
each other. Keep requests and responses on separate queues (the `flags`
field reserves virtual channels) before adding `PKT_RDREQ`.

### 4.4 Allocation runs where?
`snn_waterfall_allocator` (RTL) works, but with an A53 on the master the policy is
simpler and more flexible as C code. Recommendation: port it to the A53
driver and keep the RTL as a cross-check.

### 4.5 Single master, single chain
Every weight load and output passes through FPGA 0. With the master in the
middle it has two links, so loads and outputs to the two sides run in
parallel, and the farthest board is ~N/2 hops away. The price: all
side-to-side spike traffic crosses the master's router and links, making
the master the hot spot (accepted). A broken cable cuts off the boards
beyond it (re-enumeration renumbers the rest). Fine for v1.

### 4.6 Throughput of the in-order engine
`snn_node_controller` is deliberately in-order (correctness of the barrier). A slow
core input stalls everything behind it on that FPGA. The core contract
(always accept eventually) prevents deadlock, but a core should buffer
spikes generously.

---

## 5. Next steps
1. Bring up two AUP-ZU3 boards on Pmod cables: link LEDs, then a loopback
   frame test from the A53, then the full chain. Check timing and the
   clock-pin type (§4.1).
2. A53 software: enumeration check, DMA framing helpers, load/run sequence,
   allocator in C.
3. Vivado block design for the master: Zynq PS + AXI DMA (MM2S → `host_in`,
   S2MM ← `host_out`) + AXI-Lite to `s_axi_cfg` / `s_axi_bar`.
4. ~~A real LIF neuron core implementing the contract above~~ done:
   `snn_neuron_core`, verified end-to-end on MNIST across 3 FPGAs; board top
   `snn_fpga_top_aup_zu3` (resource estimate in section "The neuron core");
   targeted spike frames (`CORE_REG_SPIKE_TARGETS`); A53 host library
   `sw/snn_host` (load, clear, persistent input, run, output decode), verified
   by replaying its recorded register/DMA traffic into the 3-FPGA simulation
   (`tb_snn_system_mnist_host`). Next: Vivado block design (Zynq PS, AXI DMA,
   MMCM) around `snn_fpga_top_aup_zu3`, timing closure, a Linux/UIO or
   bare-metal snn_hal_t for the A53, then two-board bring-up.
5. ~~Error recovery (§4.2)~~ done: lost-frame check (frame counts in
   `DONE`, `err_frame_loss`) and the A53 retry policy.
