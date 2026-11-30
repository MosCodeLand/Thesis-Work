# Multi-FPGA SNN Fabric

Reusable SystemVerilog IP that lets several low-cost FPGAs pool their
resources into one large spiking neural network. The FPGAs form a **chain**
with the master **in the middle** (it may also sit at an end). The master is
controlled by its on-chip Cortex-A53, assigns board IDs at start-up, loads
the weights once, and then runs the network timestep by timestep. Only
spikes cross the links at run time.

This README covers **setting up the hardware** (boards, cables, switches,
LEDs) and **running the simulations**. For the design itself see
[docs/ARCHITECTURE_REVIEW.md](docs/ARCHITECTURE_REVIEW.md).

> **Status:** everything below is verified in simulation only (every
> testbench of `sim/run_all.sh` passes). It has not yet been run on real boards or through
> Vivado. Steps marked **(verify)** are the first things to check on
> hardware.

---

## 1. Which build do I use?

| Board | Link between FPGAs | Top RTL |
|---|---|---|
| **RealDigital AUP-ZU3** (XCZU3EG, no transceivers) | "Aurora over Pmod": two 8-pin Pmod cables per board | `rtl/snn_node_top_aup_zu3.sv` |
| Any FPGA with GTH/GTY transceivers | Xilinx Aurora 64B/66B IP | `rtl/snn_node_top.sv` + `scripts/gen_aurora_ip.tcl` |

Both builds use the same link protocol, router, controller and barrier.
Only the physical layer differs. **The rest of this README is about the
AUP-ZU3.**

---

## 2. What you need

- **AUP-ZU3 boards**: 2 or more, one of which is the master.
- **One straight 2x6 (12-pin) Pmod cable** for each pair of neighbouring
  boards (N boards need N-1 cables). Keep cables short: 15–20 cm or less.
  **(verify)** signal quality at 50 MHz on your cable.
- **One USB-C power supply per board** (9 V / 3 A, USB-PD). Boards are never
  powered through the Pmod cable.
- A host PC on the master's USB "PROG UART" port, for programming and the
  console.

---

## 3. Cabling

### 3.1 Chain layout

The boards are still one straight chain of cables; the master just sits in
the middle and uses both of its connectors. Example with 6 boards:

```
          side A (master's JA)                     side B (master's JB)
 +-------+      +-------+      +-------+      +--------+      +-------+      +-------+
 | ID 5  |      | ID 3  |      | ID 1  |      | ID 0   |      | ID 2  |      | ID 4  |
 |       |      |       |      |       |      | master |      |       |      |       |
 |JA   JB|======|JA   JB|======|JA   JB|======|JA    JB|======|JA   JB|======|JA   JB|
 +-------+      +-------+      +-------+      +--------+      +-------+      +-------+
  ^ unused                                                                       ^ unused
  hops from the master:  3          2              1        -        1              2
```

- **Pmod JA = link A**, **Pmod JB = link B**.
- Run each cable **from one board's JB to the next board's JA**, left to
  right. With that rule no switch settings are needed.
- Put the master **in the middle** so the farthest board is about N/2 hops
  away instead of N-1. The boards on the master's JA side are "side A",
  the ones on its JB side "side B". The sides may be uneven, and one may be
  empty (master at an end still works).
- IDs are assigned automatically, **sorted by distance from the master**,
  alternating between the sides: 1, 3, 5, … on side A and 2, 4, 6, … on
  side B; if one side is longer, its extra boards continue with the next
  numbers (4 + 1 boards: `[5] [4] [3] [1] (0) [2]`). IDs are always
  0 .. N-1 with no gaps, so the waterfall allocator fills the boards
  nearest the master first. Every daughter runs the same bitstream; there
  are no ID switches.
- Adding, removing or moving boards needs no configuration: the master
  re-enumerates both sides when a link changes. IDs depend on position, so
  software re-reads the node table after an enumeration.

### 3.2 Pmod pinout (per connector)

The Pmod header has two rows. Each row carries one direction of the link:
a forwarded clock plus 3 data wires.

| Pmod pin | Signal | | Pmod pin | Signal |
|---|---|---|---|---|
| 1 | row 0 clock | | 7 | row 1 clock |
| 2 | row 0 data 0 | | 8 | row 1 data 0 |
| 3 | row 0 data 1 | | 9 | row 1 data 1 |
| 4 | row 0 data 2 | | 10 | row 1 data 2 |
| 5 | GND | | 11 | GND |
| 6 | 3.3 V | | 12 | 3.3 V |

FPGA pins (from the AUP-ZU3 manual, Appendix A):

| Pmod pin | 1 | 2 | 3 | 4 | 7 | 8 | 9 | 10 |
|---|---|---|---|---|---|---|---|---|
| **JA** (link A) | J12 | H12 | H11 | G10 | K13 | K12 | J11 | J10 |
| **JB** (link B) | E12 | D11 | B11 | A10 | C11 | B10 | A12 | A11 |

All link pins are LVCMOS33, 8 mA, slow slew, with pull-downs
([constraints/aup_zu3_pmod.xdc](constraints/aup_zu3_pmod.xdc)).

### 3.3 Who drives which row (roles)

A straight cable joins pin *n* to pin *n*, so the two ends must transmit on
opposite rows:

| Role | Transmits on | Listens on | Default for |
|---|---|---|---|
| 0 | row 0 (pins 1–4) | row 1 (pins 7–10) | **JB** |
| 1 | row 1 (pins 7–10) | row 0 (pins 1–4) | **JA** |

JB → JA cabling therefore always pairs a role-0 end with a role-1 end.

**Role switches** (on each board; each one inverts the default role):

| Switch | Swaps the role of |
|---|---|
| **SW0** | link A (JA) |
| **SW1** | link B (JB) |

Flip a switch only when your cabling breaks the JB → JA rule:
- **JA ↔ JA cable or JB ↔ JB cable:** flip the switch for that connector on
  **one** of the two boards (not both).
- **Cable that crosses the rows** (pin 1 lands on pin 7; check with a
  multimeter): flip the switch on one end.

A role can be changed while the board is running; the link retrains by
itself.

### 3.4 Safety rules

- **Do not connect the 3.3 V wires (pins 6 and 12) between boards.** Each
  board has its own supply. Cut or remove those two wires, or use a cable
  without them. **Do connect GND** (pins 5 and 11).
- A wrong cable or switch setting **cannot make two boards fight over a
  wire.** A port only starts driving after it has checked that nobody else
  is driving its transmit row. The worst case is that the link stays down
  and the LEDs show why (section 4).
- The one case the guard cannot prevent: two role-0 ends **powered up at the
  same instant**. Each would start driving before seeing the other. The 8 mA
  drive limit keeps this harmless, but fix the switch.

---

## 4. Link status LEDs

The board top level maps `link_status` (of `snn_node_top_aup_zu3`) to the 8 white LEDs:

| LED | Link A (JA) | | LED | Link B (JB) |
|---|---|---|---|---|
| LD0 | link up | | LD4 | link up |
| LD1 | receiving / locked | | LD5 | receiving / locked |
| LD2 | driving the cable | | LD6 | driving the cable |
| LD3 | role conflict | | LD7 | role conflict |

**Reading them.** "Up" means the link is carrying traffic; "Locked" means
the PHY is aligned to the incoming data.

| Up | Locked | Driving | Conflict | Meaning | Fix |
|---|---|---|---|---|---|
| on | on | on | off | **Healthy** | — |
| off | off | off | off | Nothing heard from the other end: no cable, other board off, or **both ends role 1** | Check cable and power. If both ends are role 1, flip one switch |
| off | off | off | **on** | **Both ends role 0**: the other end already drives our transmit row | Flip the switch on one end |
| off | off | on | off | We transmit but receive nothing usable | Cable fault, other board not started, or row-crossed cable (flip a switch) |
| off | on | on | off | We receive fine, the other end does not | Look at the other board's LEDs |
| flickering | | | | Link keeps retraining | Shorter / better cable, check GND pins 5 and 11 |

The unused connectors (the outer connector of each chain end) show all
LEDs off. That is normal.

---

## 5. Power-up and bring-up

1. Cable the chain as in section 3, with the 3.3 V wires disconnected.
2. Leave SW0 and SW1 **down** if all cables run JB → JA.
3. Power the boards in any order and load the bitstreams (master bitstream
   on FPGA 0, daughter bitstream on all others).
4. Each link comes up by itself in well under a millisecond (about 50 µs
   once both ends are running): LD0/LD4 on.
5. The master enumerates the chain automatically once a link is up: side A
   first, then side B. Check on each board, in the node config registers
   (AXI-Lite `s_axi_cfg`):
   - `NODE_CFG` (0x18): `[7:0]` = this board's ID, `[15:8]` = number of
     boards, `[17]` = ID valid.
   - `LINK_UP` (0x40): both links up (except the chain ends).
   - `CHAIN_LAYOUT` (0x54): `[7:0]` boards on side A, `[15:8]` on side B.
6. Load and run a job from the A53 (barrier registers on the master,
   `s_axi_bar`; see the architecture doc, "Job flow").

**Re-cabling while running** is supported. A pulled cable drops both ends
of that link; the master re-enumerates the chain when the link returns.
A run that was in progress stops with a timeout and must be restarted by
software (weights stay loaded).

### Clocks
- `link_clk`: **50 MHz** on each board, derived locally (MMCM from the PL
  100 MHz clock on D7/D6, or from a PS PL clock). Boards do **not** need a
  shared clock; each link forwards its own clock with the data.
- `sys_clk`: the SNN logic clock, any frequency the design closes timing at.

### Watchdogs and errors
Every link and FSM has a watchdog. Events are latched per board in
`WDOG_EVENTS` (0x48, write 1 to clear) and counted in `WDOG_COUNT` (0x4C).
They can raise the interrupt via `WDOG_IRQ_EN` (0x50).

| Bit | Source | Bit | Source |
|---|---|---|---|
| 0 | link A bridge | 6 | enumeration retry |
| 1 | link B bridge | 7 | control queue self-heal |
| 2 | router | 8 | barrier (master) |
| 3 | node controller RX | **9** | **Pmod PHY A** (cable pulled / training stuck) |
| 4 | node controller TX | **10** | **Pmod PHY B** |
| 5 | neuron core timestep | | |

---

## 6. Performance (AUP-ZU3 Pmod links)

| | Per link, per direction |
|---|---|
| Raw wire rate | 3 wires x 50 Mb/s = 150 Mb/s |
| Payload measured in simulation | ~94% of the 64B/66B block rate, **≈ 17 MB/s** |
| Latency | a few µs per hop |

What that means:
- Weight loading: about 6 s per 100 MB, once per deployment.
- Spikes: about 1.2 ms per timestep for every 20 KB of spikes crossing a
  link.

Ways to go faster, in order of effort: DDR on the data wires (x2), the 6
centre pins of the Pmod+ header (x2, needs a custom cable), the Raspberry
Pi header as a wider link.

---

## 7. Simulation

Simulators (Windows, run from Git Bash):

| Tool | Install | Used by |
|---|---|---|
| Icarus Verilog 14 | OSS CAD Suite unpacked to `C:\oss-cad-suite` (github.com/YosysHQ/oss-cad-suite-build) | `sim/run_all.sh` (falls back to `C:\iverilog`) |
| Verilator 5 | `winget install MSYS2.MSYS2`, then in MSYS2: `pacman -Syu`, `pacman -S mingw-w64-ucrt-x86_64-gcc mingw-w64-ucrt-x86_64-verilator make` | `sim/run_verilator.sh` |
| Python 3 + numpy (torch for training) | | `snn/SNNPY/make_core_vectors.py` (test vectors, golden results) |

```bash
./sim/run_all.sh              # every testbench (fabric + neuron core)
./sim/run_all.sh pmod         # only tests whose name contains "pmod"
./sim/run_verilator.sh        # the same tests with Verilator
./sim/run_verilator.sh --lint # Verilator -Wall lint of the RTL
cd snn/SNNPY && python make_core_vectors.py      # MNIST vectors + golden results, one core
python make_core_vectors.py --partition three --output-dir ../SNNTB/mnist_vectors_three
```

Resource estimate without Vivado (Yosys `synth_xilinx`, UltraScale+):

```bash
./scripts/synth_estimate.sh 1    # master board top (snn_fpga_top_aup_zu3), 0 = daughter
```

| XCZU3EG | Master | Daughter | Device |
|---|---|---|---|
| LUT | ~8 500 (12 %) | ~7 600 | 70 560 |
| FF | ~5 350 (4 %) | ~4 450 | 141 120 |
| BRAM36 | 140 (65 %) | 140 | 216 |
| DSP48E2 | 10 | 10 | 360 |

128 of the BRAM36 are the core's weight memory (262 144 weights); size it with
`WEIGHT_DEPTH`. Timing still needs Vivado.

Each test prints `TEST PASSED` / `TEST FAILED`. Logs go to
`$TEMP/snn_sim/` (Icarus) and `$TEMP/snn_vl/` (Verilator). Windows Smart App
Control may refuse to run freshly compiled Verilator models; the script then
reports `BLOCKED` (not a test result).

| Test | What it proves |
|---|---|
| `tb_snn_pmod_link_phy` | Two boards on one Pmod cable: bring-up, exact delivery, bit errors never accepted, cable pull, link reset, illegal FSM states, wrong role / cable never causes contention |
| `tb_snn_system_pmod` | Six AUP-ZU3 boards on Pmod cables, master in the middle (one cable reversed, fixed by a role switch): two-sided enumeration, weight load barrier, runs, hung core, cable pulled mid-run, recovery |
| `tb_snn_system` | Same six-board scenario on the Aurora link model, plus a spike frame lost whole on a cable mid-run: the lost-frame check (frame counts in `DONE`) stops the run with `err_frame_loss`, the rerun is clean |
| `tb_snn_system_mnist` | MNIST split over 3 boards with real `snn_neuron_core`s (hidden layer on FPGA0 + FPGA1, outputs on FPGA2): load, clear, persistent image input, 25-timestep runs; every class count equals the Python golden model |
| `tb_snn_system_mnist_pmod` | The same on three complete board tops (`snn_fpga_top_aup_zu3`: node + core) over the Pmod PHY and cable model |
| `tb_snn_system_mnist_host` | The same 3-FPGA run driven by the real A53 host code: `sw/snn_host` records its register / DMA traffic (`sw/snn_host/sim/record.sh`), the testbench replays it |
| `tb_snn_neuron_core_mnist` | Whole MNIST network on one core, 20 images, bit-exact against the golden model, random back-pressure |
| `tb_snn_neuron_core` | Core corner cases: accumulator forwarding, aborted / foreign frames, persistent input, clear semantics (also while stalled mid-send), tick during a clear, input accepted while output is stalled, 510-spike frame split, invalid projection, self-healing |
| `tb_snn_mnist_top_golden` | Single-FPGA reference design with the trained weights, bit-exact |
| `tb_snn_lif_*`, `tb_snn_mnist_top` | Reference engine blocks: LIF arithmetic, dense layer, network controller and watchdog |
| others | One per block: `tb_snn_progress_watchdog`, `tb_snn_dual_clock_fifo`, `tb_snn_unsigned_divider`, `tb_snn_node_config_regs`, `tb_snn_waterfall_allocator`, `tb_snn_link_bridge`, `tb_snn_chain_router`, `tb_snn_node_controller`, `tb_snn_barrier_master` |

---

## 8. Repository map

```
rtl/
  snn_pkg.sv                  packet format, opcodes, shared types
  snn_node_top.sv             one FPGA, Aurora interface (any board)
  snn_fpga_top_aup_zu3.sv     complete AUP-ZU3 PL design: snn_node_top_aup_zu3 + snn_neuron_core (block-design module)
  snn_node_top_aup_zu3.sv     one FPGA on the AUP-ZU3 (node top + 2 Pmod PHYs), core ports external
  snn_pmod_link_phy.sv        Aurora 64B/66B over pins (3 data + clock)
  snn_pmod_pin_interface.sv   Pmod row roles, forwarded clock, drive guard
  snn_link_bridge.sv          link bridge: clock crossing, credits, recovery
  snn_chain_router.sv         chain forwarding by board ID (side of the master + distance)
  snn_node_controller.sv      enumeration, weight writes, load ack, timesteps
  snn_barrier_master.sv       master's load/run barrier (AXI-Lite to the A53)
  snn_node_config_regs.sv     per-board config/status + watchdog supervisor
  snn_axi_lite_slave.sv       AXI-Lite slave front end
  snn_dual_clock_fifo.sv      two-clock FIFO
  snn_progress_watchdog.sv    "no progress for N cycles" detector
  snn_waterfall_allocator.sv  waterfall neuron allocator (reference RTL)
  snn_unsigned_divider.sv     serial divider (used by the allocator)
snn/
  SNNRTL/snn_neuron_core.sv   event-driven LIF core for the fabric (drops into snn_node_top's core ports)
         snn_spike_input_buffer.sv, snn_synapse_accumulator.sv, snn_neuron_updater.sv   its engines
         snn_lif_neuron.sv, snn_simple_dual_port_ram.sv                                 shared blocks
         snn_mnist_top.sv, snn_lif_dense_layer.sv     single-FPGA serial reference network
  SNNTB/                      core testbenches, fixtures, generated MNIST vectors
  SNNPY/                      training, fixed-point export, golden model / vector generator
  SNNWEIGHTS/                 trained Q8 weights (layer1/2 weight + bias)
  mnist_lif_snn.pt            trained PyTorch model
  (MNIST is NOT in the repo: ~/snn_data or $SNN_DATA_DIR, see SNNPY/data_location.py; torchvision downloads it)
sw/snn_host/                A53 host library (C): barrier, node loading, clear, persistent input, run,
                              PKT_OUT decoding; hardware access through snn_hal_t
  sim/snn_host_record.c       PC build with a recording HAL (feeds tb_snn_system_mnist_host)
constraints/
  aup_zu3_pmod.xdc        AUP-ZU3 Pmod pins, switches, LEDs, link clocks
scripts/
  gen_aurora_ip.tcl       Aurora IP for boards with transceivers
  synth_estimate.sh       Yosys resource estimate of the board top (+ xilinx_primitive_blackboxes.sv)
  port_suffix_rename.py, port_prefix_convert.py   port direction naming tools
sim/                      testbenches (tb_<module>.sv), aurora_channel_model.sv, run_all.sh, run_verilator.sh
docs/
  ARCHITECTURE_REVIEW.md  design, decisions, open issues
  CODING_STYLE.md         RTL naming, TerosHDL comments, module layout, Icarus limits
```

---

## 9. Still to do before hardware

- **Board top level.** A Vivado block design wrapper that adds the Zynq PS,
  the AXI DMA and the 50 MHz MMCM. It connects
  `ja/jb ↔ i_pmod_*_pin_in / o_pmod_*_pin_out / o_pmod_*_pin_output_enable`
  (`pad = pin_output_enable ? pin_out : 'z`), `sw[1:0] → i_link_role_swap`
  and `o_link_status → led`. The XDC already uses those port names.
- **(verify)** Whether J12, K13, E12 and C11 (the clock pins) are
  clock-capable in the package file. If not, the XDC already allows it at
  50 MHz.
- **(verify)** Timing report and real-cable signal integrity.
- The A53 software (job loading, run control, allocator in C).
