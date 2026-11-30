// ---------------------------------------------------------------------------
// tb_snn_system - six complete FPGAs (snn_node_top) in a chain, master in the middle
//
//   [FPGA5]B == A[FPGA3]B == A[FPGA1]B == A[FPGA0 master]B == A[FPGA2]B == B[FPGA4]
//   <------------------ side A (link A) ----|---- side B (link B) ---->   ^ cable reversed
//   IDs:   5          3          1          0           2           4
//
// The master enumerates side A (3 boards), then side B (2 boards); IDs
// alternate between the sides by distance, so every FPGA gets ID = its index
// and the farthest board (5) is 3 hops from the master.
// Every node runs on its own sys_clk; links use the Aurora channel model and
// a PHY model that re-initialises a cable when either end requests a link
// reset. Compiled with -DPMOD_LINK the same test runs on the AUP-ZU3 build:
// every FPGA is snn_node_top_aup_zu3 ("Aurora over Pmod", own 1/6 GHz link
// clock with ppm offsets) and the cables are 2x6 Pmod cables with per-wire
// skew; the reversed cable FPGA2.B-FPGA4.B is handled with FPGA4's role
// switch, and no wire may ever be driven from both ends. Each node has a model neuron core and a model weight memory with
// posted write latency (slow on the far FPGA). A model of the Cortex-A53
// drives the master: AXI-Lite to the barrier, DMA stream in/out.
//
// Scenario
//   1. links come up one by one; the master assigns IDs 0..5 automatically
//      (layout 5 3 1 0 2 4, side counts A 3 / B 2)
//   2. job 5 on all FPGAs: load barrier ('loaded' only once every weight
//      write has LANDED), start refused before that
//   3. 6 timesteps all-to-all (spikes cross the master between the sides);
//      every spike must arrive inside its timestep; FPGA5 (3 hops) feeds the host
//   4. step mode with host-injected input spikes to FPGA5 (no reload)
//   5. FPGA2+3 (opposite sides) move to job 6; the others are not ticked
// Faults (self-healing, recovery driven by the A53 model)
//   F1. FPGA2's core hangs during a run -> FPGA2's tick watchdog sends DONE
//       with its error flag -> barrier stops with err_node_fail, FAIL_SRC=2,
//       FPGA2's config block shows the watchdog event. A53 clears and reruns:
//       clean run, weights still loaded.
//   F2. cable FPGA3-FPGA1 (side A) glitches mid-run -> run stops (barrier
//       timeout or node error), FPGA1 reports TOPO_CHANGE, the master
//       re-enumerates both sides by itself (IDs change while side A is short,
//       then come back). A53 aborts, clears, reruns: clean run.
//   F3. (Aurora build) the cable FPGA1 -> master swallows ONE whole spike frame
//       mid-run, leaving no error marker (what a link re-init can do) -> the
//       lost-frame check (frame counts in DONE) stops the run with
//       err_frame_loss, FRAME_CHECK shows one frame missing; the rerun is clean.
//   Finally every FSM in every FPGA must be back in its idle state.
// ---------------------------------------------------------------------------
`timescale 1ns/1ps


// ======================= model neuron core =======================
module tb_core import snn_pkg::*; #(
    parameter int SEED = 1
)(
    input  logic        i_clk,
    input  logic        i_rst,
    input  logic [7:0]  i_my_id,
    input  logic [7:0]  i_peer_mask,      // which nodes this core sends spikes to
    input  logic        i_out_en,         // also send an OUT frame to the host
    input  logic        i_hang,           // fault injection: ignore TICKs
    input  logic        i_strict,         // check spikes arrive inside their timestep
    input  logic        i_tick,
    input  logic [31:0] i_tick_t,
    output logic        o_tick_done,
    input  logic [63:0] i_in_tdata,
    input  logic        i_in_tlast,
    input  logic        i_in_tuser,
    input  logic        i_in_tvalid,
    output logic        o_in_tready,
    output logic [63:0] o_out_tdata,
    output logic        o_out_tlast,
    output logic        o_out_tvalid,
    input  logic        i_out_tready,
    output int          o_ticks,
    output int          o_spikes_rx,
    output int          o_host_rx,
    output int          o_aborted_rx,
    output int          o_errors,
    output logic [31:0] o_cur_t
);
    integer seed = SEED;
    logic   have_t = 0;
    initial begin
        o_tick_done = 0; o_out_tvalid = 0; o_out_tlast = 0; o_out_tdata = 0;
        o_ticks = 0; o_spikes_rx = 0; o_host_rx = 0; o_aborted_rx = 0; o_errors = 0; o_cur_t = 0;
    end

    task automatic err(input string m);
        o_errors++;
        if (o_errors <= 5) $display("%t CORE%0d ERROR: %s", $time, i_my_id, m);
    endtask

    // ---------------- receive side ----------------
    snn_hdr_t    h;
    logic        in_fr = 0;
    int          b, fsrc;
    logic [31:0] ft;
    always @(posedge i_clk) begin
        o_in_tready <= ({$random(seed)} % 4) != 0;
        if (!i_rst && i_in_tvalid && o_in_tready) begin
            if (i_in_tuser) begin                        // aborted frame: discard it
                o_aborted_rx++;
                in_fr = 0;
            end else if (!in_fr) begin
                h = i_in_tdata;
                fsrc = h.src; ft = h.arg; b = 1;
                if (h.ptype != PKT_SPIKE) err("non-spike frame at core");
                if (i_strict) begin
                    if (!have_t)          err("spike before any TICK");
                    else if (ft != o_cur_t) err($sformatf("spike from t=%0d (node %0d) arrived while at t=%0d: BARRIER VIOLATION",
                                                        ft, fsrc, o_cur_t));
                end
                in_fr = !i_in_tlast;
            end else begin
                if (i_in_tdata[63:48] == 16'h4057) o_host_rx++;
                else if (i_in_tdata != {16'(ft), 8'(fsrc), 8'(i_my_id), 32'(b)}) err("spike payload corrupted");
                b++;
                if (i_in_tlast) begin
                    in_fr = 0;
                    if (i_in_tdata[63:48] != 16'h4057) o_spikes_rx++;
                end
            end
        end
    end

    // ---------------- send side ----------------
    task automatic send_beat(input logic [63:0] d, input logic l);
        @(posedge i_clk); #1;
        o_out_tdata = d; o_out_tlast = l; o_out_tvalid = 1;
        @(posedge i_clk);
        while (!i_out_tready) @(posedge i_clk);
        #1 o_out_tvalid = 0;
    endtask

    logic [31:0] t;
    int          n;
    initial begin
        forever begin
            @(posedge i_clk);
            if (i_tick) begin
                t = i_tick_t; o_cur_t = i_tick_t; have_t = 1;
                o_ticks++;
                if (!i_hang) begin
                    repeat ({$random(seed)} % 40) @(posedge i_clk);
                    for (int j = 0; j < 8; j++) begin
                        if (i_peer_mask[j] && j != i_my_id) begin
                            n = 1 + {$random(seed)} % 4;
                            send_beat(mk_hdr(PKT_SPIKE, 8'(j), i_my_id, 8'(n), t), 1'b0);
                            for (int i = 1; i <= n; i++) send_beat({16'(t), i_my_id, 8'(j), 32'(i)}, i == n);
                        end
                    end
                    if (i_out_en) begin
                        send_beat(mk_hdr(PKT_OUT, 8'd0, i_my_id, 8'd1, t), 1'b0);
                        send_beat({32'hD00D_0000, t}, 1'b1);
                    end
                    @(posedge i_clk); #1 o_tick_done = 1;
                    @(posedge i_clk); #1 o_tick_done = 0;
                end
            end
        end
    end
endmodule

// ======================= model weight memory =======================
module tb_wmem #(
    parameter int SEED = 1,
    parameter int LAT  = 8
)(
    input  logic        i_clk,
    input  logic        i_rst,
    input  logic        i_wr_valid,
    input  logic [63:0] i_wr_addr,
    input  logic [63:0] i_wr_data,
    output logic        o_wr_ready,
    output logic        o_wr_idle,
    output int          o_landed
);
    integer seed = SEED;
    logic [63:0] mem [1024];
    logic [63:0] qa [256], qd [256];
    longint      qdue [256];
    int          qh = 0, qt = 0;
    longint      now = 0;
    initial begin
        o_landed = 0; o_wr_ready = 0;
        for (int i = 0; i < 1024; i++) mem[i] = '0;
    end
    assign o_wr_idle = (qh == qt);
    always @(posedge i_clk) begin
        now++;
        o_wr_ready <= ({$random(seed)} % 3) != 0;
        if (qh != qt && qdue[qh % 256] <= now) begin
            mem[qa[qh % 256][12:3]] = qd[qh % 256];
            qh++;
            o_landed++;
        end
        if (i_wr_valid && o_wr_ready && !i_rst) begin
            qa[qt % 256] = i_wr_addr; qd[qt % 256] = i_wr_data; qdue[qt % 256] = now + LAT;
            qt++;
        end
    end
endmodule

// ======================= top =======================
module tb_snn_system import snn_pkg::*;;
    localparam int N = 6;

    logic rst = 1;
    logic uclk = 0;
    always #3.1 uclk = ~uclk;
    logic [N-1:0] sclk = '0;
    always #2.0 sclk[0] = ~sclk[0];
    always #2.2 sclk[1] = ~sclk[1];
    always #1.8 sclk[2] = ~sclk[2];
    always #2.5 sclk[3] = ~sclk[3];
    always #2.1 sclk[4] = ~sclk[4];
    always #1.9 sclk[5] = ~sclk[5];

    // per node, per port (index n*2+p, p: 0 = link A, 1 = link B)
    logic [63:0] ptx_d [2*N];  logic [7:0] ptx_k [2*N];  logic ptx_l [2*N], ptx_v [2*N], ptx_r [2*N];
    logic [63:0] prx_d [2*N];  logic [7:0] prx_k [2*N];  logic prx_l [2*N], prx_v [2*N];
    logic        pup [2*N], prq [2*N];

`ifdef PMOD_LINK
    `define NODE_TOP u_fpga.u_node
    // per node, per port (n*2+p): Pmod pads
    logic [7:0]   pi [2*N], po [2*N], poe [2*N];
    logic [N-1:0] lclk = '0;
    always #3.000 lclk[0] = ~lclk[0];
    always #3.002 lclk[1] = ~lclk[1];
    always #2.998 lclk[2] = ~lclk[2];
    always #3.004 lclk[3] = ~lclk[3];
    always #2.997 lclk[4] = ~lclk[4];
    always #3.003 lclk[5] = ~lclk[5];
    logic [4:0] cable_up = 5'b00000;
    logic [4:0] cont;
    int         contention = 0;
    pmod_cable_model #(.D0(0.3)) cab0 (.i_ok(cable_up[0]), .i_xo(po[3]), .i_xoe(poe[3]), .i_yo(po[0]), .i_yoe(poe[0]),
                                 .o_xi(pi[3]), .o_yi(pi[0]), .o_contention(cont[0]));      // FPGA1.B <-> FPGA0.A (side A)
    pmod_cable_model #(.D0(0.5)) cab1 (.i_ok(cable_up[1]), .i_xo(po[1]), .i_xoe(poe[1]), .i_yo(po[4]), .i_yoe(poe[4]),
                                 .o_xi(pi[1]), .o_yi(pi[4]), .o_contention(cont[1]));      // FPGA0.B <-> FPGA2.A (side B)
    pmod_cable_model #(.D0(0.4)) cab2 (.i_ok(cable_up[2]), .i_xo(po[7]), .i_xoe(poe[7]), .i_yo(po[2]), .i_yoe(poe[2]),
                                 .o_xi(pi[7]), .o_yi(pi[2]), .o_contention(cont[2]));      // FPGA3.B <-> FPGA1.A
    pmod_cable_model #(.D0(0.2)) cab3 (.i_ok(cable_up[3]), .i_xo(po[5]), .i_xoe(poe[5]), .i_yo(po[9]), .i_yoe(poe[9]),
                                 .o_xi(pi[5]), .o_yi(pi[9]), .o_contention(cont[3]));      // FPGA2.B <-> FPGA4.B (reversed)
    pmod_cable_model #(.D0(0.6)) cab4 (.i_ok(cable_up[4]), .i_xo(po[11]), .i_xoe(poe[11]), .i_yo(po[6]), .i_yoe(poe[6]),
                                 .o_xi(pi[11]), .o_yi(pi[6]), .o_contention(cont[4]));     // FPGA5.B <-> FPGA3.A
    assign pi[8]  = poe[8]  & po[8];        // unplugged Pmods (FPGA4.A, FPGA5.A): pull-downs
    assign pi[10] = poe[10] & po[10];
    always @(posedge lclk[0]) if (|cont) contention++;
`else
    `define NODE_TOP u_fpga
    // physical cables with a PHY model: re-init when either end asks
    logic [4:0] cable_up = 5'b00000;
    logic [4:0] reinit   = 5'b00000;
    logic [4:0] chan;
    int         reinits  = 0;
    assign chan = cable_up & ~reinit;

    `define CABLE(K, X, Y) \
        aurora_channel_model #(.LATENCY_CYCLES(20), .RANDOM_SEED(10+2*K)) channel_``K``_xy ( \
            .i_user_clk(uclk), .i_channel_up(chan[K]), \
            .i_tx_tdata(ptx_d[X]), .i_tx_tkeep(ptx_k[X]), .i_tx_tlast(ptx_l[X]), .i_tx_tvalid(ptx_v[X]), .o_tx_tready(ptx_r[X]), \
            .o_rx_tdata(prx_d[Y]), .o_rx_tkeep(prx_k[Y]), .o_rx_tlast(prx_l[Y]), .o_rx_tvalid(prx_v[Y])); \
        aurora_channel_model #(.LATENCY_CYCLES(20), .RANDOM_SEED(11+2*K)) channel_``K``_yx ( \
            .i_user_clk(uclk), .i_channel_up(chan[K]), \
            .i_tx_tdata(ptx_d[Y]), .i_tx_tkeep(ptx_k[Y]), .i_tx_tlast(ptx_l[Y]), .i_tx_tvalid(ptx_v[Y]), .o_tx_tready(ptx_r[Y]), \
            .o_rx_tdata(prx_d[X]), .o_rx_tkeep(prx_k[X]), .o_rx_tlast(prx_l[X]), .o_rx_tvalid(prx_v[X])); \
        assign pup[X] = chan[K]; \
        assign pup[Y] = chan[K]; \
        always @(posedge uclk) if ((prq[X] || prq[Y]) && !reinit[K]) begin \
            reinits++; reinit[K] <= 1'b1; \
            fork begin wait (!prq[X] && !prq[Y]); #500 reinit[K] <= 1'b0; end join_none \
        end

    `CABLE(0, 3, 0)      // FPGA1.B <-> FPGA0.A   (master's side A)
    `CABLE(1, 1, 4)      // FPGA0.B <-> FPGA2.A   (master's side B)
    `CABLE(2, 7, 2)      // FPGA3.B <-> FPGA1.A
    `CABLE(3, 5, 9)      // FPGA2.B <-> FPGA4.B   (reversed)
    `CABLE(4, 11, 6)     // FPGA5.B <-> FPGA3.A

    // unconnected ports: FPGA4.A (8) and FPGA5.A (10)
    assign pup[8] = 1'b0; assign prx_v[8] = 1'b0; assign prx_d[8] = '0; assign prx_k[8] = 8'hFF;
    assign prx_l[8] = 1'b0; assign ptx_r[8] = 1'b0;
    assign pup[10] = 1'b0; assign prx_v[10] = 1'b0; assign prx_d[10] = '0; assign prx_k[10] = 8'hFF;
    assign prx_l[10] = 1'b0; assign ptx_r[10] = 1'b0;
`endif

    // ---------------- per-node signals ----------------
    logic [63:0] ci_d [N], co_d [N];
    logic        ci_l [N], ci_u [N], ci_v [N], ci_r [N], co_l [N], co_v [N], co_r [N];
    logic        tick [N], tick_done [N];
    logic [31:0] tick_t [N], cur_t [N];
    logic        wv [N], wrdy [N], widle [N];
    logic [63:0] wa [N], wd [N];
    logic [7:0]  nid [N], nnum [N];
    logic        edone [N];
    logic [1:0]  lup [N];
    logic [15:0] rdrop [N];
    logic [7:0]  peer_mask [N];
    logic        out_en [N], hang [N];
    logic        strict = 1'b1;
    int          ticks [N], spikes_rx [N], host_rx [N], ab_rx [N], cerr [N], landed [N];

    // host (master only)
    logic [63:0] hi_d = 0, ho_d;
    logic        hi_l = 0, hi_v = 0, hi_r, ho_l, ho_u, ho_v, ho_r;
    logic        irq;

    // barrier AXI-Lite (master only)
    logic [7:0]  b_awaddr = 0, b_araddr = 0;
    logic        b_awvalid = 0, b_wvalid = 0, b_bready = 0, b_arvalid = 0, b_rready = 0;
    logic [31:0] b_wdata = 0, b_rdata;
    logic        b_awready, b_wready, b_bvalid, b_arready, b_rvalid;

    genvar g;
    generate
        for (g = 0; g < N; g++) begin : node
            logic [31:0] c_rdata;
            logic        c_awready, c_wready, c_bvalid, c_arready, c_rvalid, irq_n;
            logic [1:0]  c_bresp, c_rresp;
            logic [63:0] hod;
            logic        hol, hou, hov, hir;
            logic [15:0] wdev;

`ifdef PMOD_LINK
            snn_node_top_aup_zu3 #(.IS_MASTER(g == 0), .NEURON_CAPACITY(32'd100), .SYNAPSE_CAPACITY(32'd4096),
                           .AUTO_ENUMERATION_DELAY_CYCLES(3000), .ROUTER_WATCHDOG_CYCLES(2000), .CONTROLLER_WATCHDOG_CYCLES(4000),
                           .LINK_WATCHDOG_CYCLES(20000), .TICK_WATCHDOG_CYCLES(20000), .ENUMERATION_WATCHDOG_CYCLES(50000)) u_fpga (
                .i_rst(rst), .i_sys_clk(sclk[g]), .i_link_clk(lclk[g]),
                .i_pmod_a_pin_in(pi[2*g]), .o_pmod_a_pin_out(po[2*g]), .o_pmod_a_pin_output_enable(poe[2*g]),
                .i_pmod_b_pin_in(pi[2*g+1]), .o_pmod_b_pin_out(po[2*g+1]), .o_pmod_b_pin_output_enable(poe[2*g+1]),
                .i_link_role_swap(g == 4 ? 2'b10 : 2'b00), .o_link_status(),
`else
            snn_node_top #(.IS_MASTER(g == 0), .NEURON_CAPACITY(32'd100), .SYNAPSE_CAPACITY(32'd4096),
                           .AUTO_ENUMERATION_DELAY_CYCLES(3000), .ROUTER_WATCHDOG_CYCLES(2000), .CONTROLLER_WATCHDOG_CYCLES(4000),
                           .LINK_WATCHDOG_CYCLES(20000), .TICK_WATCHDOG_CYCLES(20000), .ENUMERATION_WATCHDOG_CYCLES(50000)) u_fpga (
                .i_rst(rst), .i_sys_clk(sclk[g]),
                .i_link_a_user_clk(uclk), .i_link_a_phy_channel_up(pup[2*g]),
                .o_link_a_phy_tx_tdata(ptx_d[2*g]), .o_link_a_phy_tx_tkeep(ptx_k[2*g]), .o_link_a_phy_tx_tlast(ptx_l[2*g]), .o_link_a_phy_tx_tvalid(ptx_v[2*g]),
                .i_link_a_phy_tx_tready(ptx_r[2*g]),
                .i_link_a_phy_rx_tdata(prx_d[2*g]), .i_link_a_phy_rx_tkeep(prx_k[2*g]), .i_link_a_phy_rx_tlast(prx_l[2*g]), .i_link_a_phy_rx_tvalid(prx_v[2*g]),
                .o_link_a_reset_request(prq[2*g]),
                .i_link_b_user_clk(uclk), .i_link_b_phy_channel_up(pup[2*g+1]),
                .o_link_b_phy_tx_tdata(ptx_d[2*g+1]), .o_link_b_phy_tx_tkeep(ptx_k[2*g+1]), .o_link_b_phy_tx_tlast(ptx_l[2*g+1]), .o_link_b_phy_tx_tvalid(ptx_v[2*g+1]),
                .i_link_b_phy_tx_tready(ptx_r[2*g+1]),
                .i_link_b_phy_rx_tdata(prx_d[2*g+1]), .i_link_b_phy_rx_tkeep(prx_k[2*g+1]), .i_link_b_phy_rx_tlast(prx_l[2*g+1]), .i_link_b_phy_rx_tvalid(prx_v[2*g+1]),
                .o_link_b_reset_request(prq[2*g+1]),
                .i_phy_watchdog_toggles(2'b00),
`endif
                .i_s_axi_cfg_awaddr(8'd0), .i_s_axi_cfg_awvalid(1'b0), .o_s_axi_cfg_awready(c_awready),
                .i_s_axi_cfg_wdata(32'd0), .i_s_axi_cfg_wstrb(4'hF), .i_s_axi_cfg_wvalid(1'b0),
                .o_s_axi_cfg_wready(c_wready), .o_s_axi_cfg_bresp(c_bresp), .o_s_axi_cfg_bvalid(c_bvalid),
                .i_s_axi_cfg_bready(1'b1), .i_s_axi_cfg_araddr(8'd0), .i_s_axi_cfg_arvalid(1'b0),
                .o_s_axi_cfg_arready(c_arready), .o_s_axi_cfg_rdata(c_rdata), .o_s_axi_cfg_rresp(c_rresp),
                .o_s_axi_cfg_rvalid(c_rvalid), .i_s_axi_cfg_rready(1'b1),
                .i_s_axi_bar_awaddr(g == 0 ? b_awaddr : 8'd0), .i_s_axi_bar_awvalid(g == 0 ? b_awvalid : 1'b0),
                .o_s_axi_bar_awready(), .i_s_axi_bar_wdata(b_wdata), .i_s_axi_bar_wstrb(4'hF),
                .i_s_axi_bar_wvalid(g == 0 ? b_wvalid : 1'b0), .o_s_axi_bar_wready(),
                .o_s_axi_bar_bresp(), .o_s_axi_bar_bvalid(), .i_s_axi_bar_bready(b_bready),
                .i_s_axi_bar_araddr(b_araddr), .i_s_axi_bar_arvalid(g == 0 ? b_arvalid : 1'b0),
                .o_s_axi_bar_arready(), .o_s_axi_bar_rdata(), .o_s_axi_bar_rresp(), .o_s_axi_bar_rvalid(),
                .i_s_axi_bar_rready(b_rready), .o_irq(irq_n),
                .o_core_in_tdata(ci_d[g]), .o_core_in_tlast(ci_l[g]), .o_core_in_tuser(ci_u[g]),
                .o_core_in_tvalid(ci_v[g]), .i_core_in_tready(ci_r[g]),
                .i_core_out_tdata(co_d[g]), .i_core_out_tlast(co_l[g]), .i_core_out_tvalid(co_v[g]), .o_core_out_tready(co_r[g]),
                .o_core_tick_pulse(tick[g]), .o_core_tick_timestep(tick_t[g]), .i_core_tick_done(tick_done[g]), .i_core_timestep(cur_t[g]),
                .o_weight_write_valid(wv[g]), .o_weight_write_addr(wa[g]), .o_weight_write_data(wd[g]),
                .i_weight_write_ready(wrdy[g]), .i_weight_memory_idle(widle[g]),
                .i_host_in_tdata(hi_d), .i_host_in_tlast(hi_l), .i_host_in_tvalid(g == 0 ? hi_v : 1'b0), .o_host_in_tready(hir),
                .o_host_out_tdata(hod), .o_host_out_tlast(hol), .o_host_out_tuser(hou), .o_host_out_tvalid(hov),
                .i_host_out_tready(g == 0 ? ho_r : 1'b1),
                .i_enumeration_start(1'b0),
                .o_node_id(nid[g]), .o_num_nodes(nnum[g]), .o_enumeration_done(edone[g]), .o_link_up(lup[g]),
                .o_route_dropped_frame_count(rdrop[g]), .o_watchdog_event_pulses(wdev));

            tb_core #(.SEED(100 + g)) core (
                .i_clk(sclk[g]), .i_rst(rst), .i_my_id(nid[g]), .i_peer_mask(peer_mask[g]), .i_out_en(out_en[g]),
                .i_hang(hang[g]), .i_strict(strict),
                .i_tick(tick[g]), .i_tick_t(tick_t[g]), .o_tick_done(tick_done[g]),
                .i_in_tdata(ci_d[g]), .i_in_tlast(ci_l[g]), .i_in_tuser(ci_u[g]), .i_in_tvalid(ci_v[g]), .o_in_tready(ci_r[g]),
                .o_out_tdata(co_d[g]), .o_out_tlast(co_l[g]), .o_out_tvalid(co_v[g]), .i_out_tready(co_r[g]),
                .o_ticks(ticks[g]), .o_spikes_rx(spikes_rx[g]), .o_host_rx(host_rx[g]), .o_aborted_rx(ab_rx[g]),
                .o_errors(cerr[g]), .o_cur_t(cur_t[g]));

            tb_wmem #(.SEED(200 + g), .LAT(g == 5 ? 400 : 8)) wmem (
                .i_clk(sclk[g]), .i_rst(rst), .i_wr_valid(wv[g]), .i_wr_addr(wa[g]), .i_wr_data(wd[g]),
                .o_wr_ready(wrdy[g]), .o_wr_idle(widle[g]), .o_landed(landed[g]));

            if (g == 0) begin : m
                assign hi_r = hir; assign ho_d = hod; assign ho_l = hol; assign ho_u = hou; assign ho_v = hov;
                assign irq = irq_n;
                assign b_awready = u_fpga.o_s_axi_bar_awready; assign b_wready = u_fpga.o_s_axi_bar_wready;
                assign b_bvalid = u_fpga.o_s_axi_bar_bvalid;   assign b_arready = u_fpga.o_s_axi_bar_arready;
                assign b_rvalid = u_fpga.o_s_axi_bar_rvalid;   assign b_rdata = u_fpga.o_s_axi_bar_rdata;
            end
        end
    endgenerate

    // ---------------- A53 model: AXI-Lite to the barrier ----------------
    task automatic axw(input logic [7:0] a, input logic [31:0] d);
        bit aw_done, w_done;
        aw_done = 0; w_done = 0;
        @(posedge sclk[0]); #0.5;
        b_awaddr = a; b_wdata = d; b_awvalid = 1; b_wvalid = 1;
        while (!(aw_done && w_done)) begin
            @(posedge sclk[0]);
            if (b_awvalid && b_awready) aw_done = 1;
            if (b_wvalid && b_wready)   w_done  = 1;
            #0.5; if (aw_done) b_awvalid = 0; if (w_done) b_wvalid = 0;
        end
        b_bready = 1;
        @(posedge sclk[0]); while (!b_bvalid) @(posedge sclk[0]);
        #0.5 b_bready = 0;
    endtask
    task automatic axr(input logic [7:0] a, output logic [31:0] d);
        @(posedge sclk[0]); #0.5;
        b_araddr = a; b_arvalid = 1;
        @(posedge sclk[0]); while (!b_arready) @(posedge sclk[0]);
        #0.5 b_arvalid = 0; b_rready = 1;
        @(posedge sclk[0]); while (!b_rvalid) @(posedge sclk[0]);
        d = b_rdata;
        #0.5 b_rready = 0;
    endtask
    localparam logic [7:0] CTRL = 8'h00, JOB = 8'h04, NODES = 8'h08, STEPS = 8'h0C,
                           TMO = 8'h10, STATUS = 8'h14, CUR_T = 8'h18, IRQEN = 8'h28, FAIL_SRC = 8'h30;

    // ---------------- A53 model: host DMA stream ----------------
    integer hseed = 999;
    task automatic hsend(input logic [63:0] d, input logic l);
        @(posedge sclk[0]); #0.5;
        while (({$random(hseed)} % 4) == 0) begin @(posedge sclk[0]); #0.5; end
        hi_d = d; hi_l = l; hi_v = 1;
        @(posedge sclk[0]);
        while (!hi_r) @(posedge sclk[0]);
        #0.5 hi_v = 0;
    endtask

    task automatic host_ctrl(input logic [7:0] op, input logic [7:0] dst, input logic [63:0] p0,
                             input logic [63:0] p1, input int len);
        hsend(mk_ctrl(op, 1'b0, dst, 8'd0, 8'(len), 24'd0), len == 0);
        if (len >= 1) hsend(p0, len == 1);
        if (len >= 2) hsend(p1, 1'b1);
    endtask

    function automatic logic [63:0] wval(input int n, input int f, input int i);
        return {16'hBEEF, 8'(n), 8'(f), 32'(i)};
    endfunction

    task automatic host_load_node(input int n, input logic [31:0] job);
        host_ctrl(OP_JOB_ASSIGN, 8'(n), {job, 32'd25}, {32'd16, 32'd0}, 2);
        for (int f = 0; f < 2; f++) begin
            hsend(mk_hdr(PKT_WR, 8'(n), 8'd0, 8'd9, 32'd0), 1'b0);
            hsend(64'h200 + f * 64'h40, 1'b0);
            for (int i = 0; i < 8; i++) hsend(wval(n, f, i), i == 7);
        end
        host_ctrl(OP_LOAD_END, 8'(n), {job, 32'd0}, 64'd0, 1);
    endtask

    // ---------------- host output collector ----------------
    int          out_n = 0, out_err = 0;
    logic [31:0] out_t [256];
    logic [7:0]  out_src [256];
    logic        ho_in_fr = 0;
    snn_hdr_t    oh;
    integer      oseed = 4242;
    always @(posedge sclk[0]) begin
        ho_r <= ({$random(oseed)} % 3) != 0;
        if (ho_v && ho_r) begin
            if (ho_u) ho_in_fr = 0;                      // aborted output frame
            else if (!ho_in_fr) begin
                oh = ho_d;
                if (oh.ptype != PKT_OUT) out_err++;
                if (out_n < 256) begin out_t[out_n] = oh.arg; out_src[out_n] = oh.src; end
                ho_in_fr = !ho_l;
            end else if (ho_l) begin
                ho_in_fr = 0; out_n++;
            end
        end
    end

    // ---------------- "loaded only after all data loaded" monitor ----------------
    int   expect_landed = 0, loaded_early = 0, tot_landed;
    logic loaded_q = 0;
    always @(posedge sclk[0]) begin
        tot_landed = 0;
        for (int n = 0; n < N; n++) tot_landed = tot_landed + landed[n];
        if (node[0].`NODE_TOP.g_barrier.u_barrier_master.weights_loaded && !loaded_q && tot_landed < expect_landed) begin
            loaded_early++;
            $display("%t ERROR: barrier said 'loaded' with only %0d of %0d weight writes landed",
                     $time, tot_landed, expect_landed);
        end
        loaded_q <= node[0].`NODE_TOP.g_barrier.u_barrier_master.weights_loaded;
    end

    // count enumerations completed by the master
    int   enum_rounds = 0;
    logic edone0_q = 0;
    always @(posedge sclk[0]) begin
        if (edone[0] && !edone0_q) enum_rounds++;
        edone0_q <= edone[0];
    end

    // ---------------- checks ----------------
    int fails = 0;
    task automatic chk(input bit c, input string m);
        if (!c) begin fails++; $display("%t FAIL %s", $time, m); end
        else $display("ok   %s", m);
    endtask

    logic [31:0] v;
    task automatic wait_status(input int bitn, input int max_polls, output bit ok);
        ok = 0;
        for (int k = 0; k < max_polls && !ok; k++) begin
            axr(STATUS, v);
            if (v[bitn]) ok = 1;
            else repeat (50) @(posedge sclk[0]);
        end
    endtask

    // wait until the run stops for any reason (finished, error, timeout)
    task automatic wait_stopped(input int max_polls);
        bit stopped;
        stopped = 0;
        for (int k = 0; k < max_polls && !stopped; k++) begin
            axr(STATUS, v);
            if (!v[2]) stopped = 1;
            else repeat (50) @(posedge sclk[0]);
        end
    endtask

    task automatic all_chain_ok(input string m);
        bit good;
        good = 1;
        for (int n = 0; n < N; n++) if (nid[n] != n || nnum[n] != N || !edone[n]) good = 0;
        chk(good, m);
    endtask

    function automatic bit all_enumerated();
        all_enumerated = 1;
        for (int n = 0; n < N; n++) if (!edone[n]) all_enumerated = 0;
    endfunction

    function automatic int core_errors();
        core_errors = 0;
        for (int n = 0; n < N; n++) core_errors = core_errors + cerr[n];
    endfunction

    bit got;
    int t0 [N];
    int mem_ok, er0, ab0;

    initial begin
        for (int n = 0; n < N; n++) begin peer_mask[n] = 4'b0000; out_en[n] = 1'b0; hang[n] = 1'b0; end
        #100 rst = 0;

        // ===== 1. bring up the chain one cable at a time; master assigns IDs =====
        #1000 cable_up[0] = 1;                       // FPGA1 - master (side A)
        #1500 cable_up[1] = 1;                       // master - FPGA2 (side B)
        #1500 cable_up[2] = 1;                       // FPGA3 - FPGA1
        #1500 cable_up[3] = 1;                       // FPGA2 - FPGA4 (reversed)
        #1500 cable_up[4] = 1;                       // FPGA5 - FPGA3
        while (!all_enumerated()) @(posedge sclk[0]);
        #2000;
        all_chain_ok("IDs alternate by distance: layout 5 3 1 (0) 2 4, every FPGA knows there are 6");
        chk(node[0].`NODE_TOP.u_controller.o_side_a_count == 3 && node[0].`NODE_TOP.u_controller.o_side_b_count == 2 &&
            node[5].`NODE_TOP.u_controller.o_side_a_count == 3 && node[4].`NODE_TOP.u_controller.o_side_b_count == 2,
            "chain layout known everywhere: side A 3 boards, side B 2 boards");
        chk(node[1].`NODE_TOP.u_controller.o_upstream_port == PORT_B && node[1].`NODE_TOP.u_controller.o_downstream_port == PORT_A &&
            node[2].`NODE_TOP.u_controller.o_upstream_port == PORT_A && node[2].`NODE_TOP.u_controller.o_downstream_port == PORT_B,
            "boards next to the master face it on both sides (FPGA1 up = B, FPGA2 up = A)");
        chk(node[4].`NODE_TOP.u_controller.o_upstream_port == PORT_B && node[4].`NODE_TOP.u_controller.o_downstream_port == PORT_NONE &&
            node[5].`NODE_TOP.u_controller.o_upstream_port == PORT_B && node[5].`NODE_TOP.u_controller.o_downstream_port == PORT_NONE,
            "FPGA4 detected its reversed cable (upstream = link B); FPGA4 and FPGA5 are the chain ends");

        // ===== 2. job 5: load barrier =====
        axw(JOB, 32'd5); axw(NODES, 32'd6); axw(STEPS, 32'd6); axw(TMO, 32'd60000); axw(IRQEN, 32'h1);
        axw(CTRL, 32'h1);
        axw(CTRL, 32'h2);
        axr(STATUS, v);
        chk(v[8] && !v[2], "start refused before weights are loaded");
        axw(STATUS, 32'h3F00);

        expect_landed = N * 16;
        for (int n = 0; n < N; n++) host_load_node(n, 32'd5);
        wait_status(1, 400, got);
        chk(got, "all 6 FPGAs acknowledged their weights: loaded");
        chk(loaded_early == 0, "'loaded' did not rise before every weight write had landed");
        mem_ok = 1;
        for (int i = 0; i < 8; i++) begin
            if (node[0].wmem.mem[(64'h200 + 8*i) >> 3] != wval(0, 0, i)) mem_ok = 0;
            if (node[2].wmem.mem[(64'h240 + 8*i) >> 3] != wval(2, 1, i)) mem_ok = 0;
            if (node[3].wmem.mem[(64'h200 + 8*i) >> 3] != wval(3, 0, i)) mem_ok = 0;
            if (node[5].wmem.mem[(64'h240 + 8*i) >> 3] != wval(5, 1, i)) mem_ok = 0;
        end
        chk(mem_ok, "weights landed at the right addresses on the right FPGAs");

        // ===== 3. run 6 timesteps, all-to-all =====
        for (int n = 0; n < N; n++) begin peer_mask[n] = 8'h3F; t0[n] = ticks[n]; end
        out_en[5] = 1;
        axw(CTRL, 32'h2);
        wait_status(3, 2000, got);
        chk(got && irq, "run of 6 timesteps finished, irq raised");
        // spikes of the LAST timestep are not ordered before "finished" (no TICK follows them):
        // give in-flight frames on the slow Pmod links time to arrive
        for (int w = 0; w < 5000 && !(spikes_rx[0] == 30 && spikes_rx[1] == 30 && spikes_rx[2] == 30 &&
                                     spikes_rx[3] == 30 && spikes_rx[4] == 30 && spikes_rx[5] == 30); w++) @(posedge sclk[0]);
        mem_ok = 1;
        for (int n = 0; n < N; n++) if (spikes_rx[n] != 30) mem_ok = 0;
        if (!mem_ok) $display("spike frames received per FPGA: %0d %0d %0d %0d %0d %0d (aborted %0d %0d %0d %0d %0d %0d)",
                              spikes_rx[0], spikes_rx[1], spikes_rx[2], spikes_rx[3], spikes_rx[4], spikes_rx[5],
                              ab_rx[0], ab_rx[1], ab_rx[2], ab_rx[3], ab_rx[4], ab_rx[5]);
        chk(mem_ok, "every FPGA received 5 peers x 6 timesteps = 30 spike frames (across the master)");
        chk(core_errors() == 0, "no spike arrived outside its timestep");
        chk(out_n == 6 && out_err == 0 && out_t[5] == 5 && out_src[5] == 5, "host received FPGA5's 6 outputs in order (3 hops)");

        // ===== 4. step mode with host input spikes =====
        out_en[5] = 0;
        axw(CTRL, 32'h100);
        axw(CTRL, 32'h102);
        for (int s = 0; s < 5; s++) begin
            wait_status(4, 2000, got);
            axr(CUR_T, v);
            hsend(mk_hdr(PKT_SPIKE, 8'd5, 8'd0, 8'd1, v - 1), 1'b0);
            hsend({16'h4057, 16'd0, 32'(v - 1)}, 1'b1);
            axw(CTRL, 32'h108);
        end
        wait_status(3, 2000, got);
        repeat (200) @(posedge sclk[0]);
        chk(got && host_rx[5] == 5, "step mode: FPGA5 (3 hops) received all 5 host input spikes");
        axw(CTRL, 32'h000);

        // ===== F1. FPGA2's core hangs mid-run =====
        $display("--- F1: FPGA2 core hangs ---");
        axw(IRQEN, 32'h3);
        hang[2] = 1;
        axw(CTRL, 32'h2);
        wait_stopped(4000);
        axr(STATUS, v);
        chk(v[11] && !v[2], "barrier stopped the run with err_node_fail");
        axr(FAIL_SRC, v);
        chk(v == 2, "FAIL_SRC = 2: the hung FPGA is identified");
        chk(node[2].`NODE_TOP.u_config_regs.watchdog_events[5], "FPGA2's watchdog supervisor recorded the core-timestep watchdog");
        chk(irq, "error interrupt raised to the A53");
        hang[2] = 0;
        strict = 0;
        repeat (3000) @(posedge sclk[0]);
        strict = 1;
        axw(STATUS, 32'h3F00);
        for (int n = 0; n < N; n++) t0[n] = ticks[n];
        er0 = core_errors();
        axw(CTRL, 32'h2);
        wait_status(3, 2000, got);
        chk(got && ticks[2] - t0[2] == 6, "rerun after F1 completes (no reload needed)");
        chk(core_errors() == er0, "rerun after F1: every spike inside its timestep");

        // ===== F2. cable FPGA3-FPGA1 (side A) glitches mid-run =====
        $display("--- F2: cable glitch ---");
        ab0 = enum_rounds;
        axw(TMO, 32'd20000);
        axw(STEPS, 32'd40);
        axw(CTRL, 32'h2);
        repeat (800) @(posedge sclk[0]);
        cable_up[2] = 0;
        strict = 0;                                  // the glitched run is allowed to be messy
`ifdef PMOD_LINK
        #10000 cable_up[2] = 1;                      // longer than the PHY alive watchdog (~6 us)
`else
        #2000 cable_up[2] = 1;
`endif
        wait_stopped(4000);
        axr(STATUS, v);
        $display("     glitched run ended: STATUS=0x%04h (finished=%0d timeout=%0d node_fail=%0d)", v, v[3], v[9], v[11]);
        axw(CTRL, 32'h4);                            // abort whatever is left
        repeat (40000) @(posedge sclk[0]);           // the chain re-enumerates by itself
        chk(enum_rounds > ab0, "master re-enumerated the chain by itself after the glitch");
        all_chain_ok("after the glitch: IDs 0..5 and node count 6 restored everywhere");
`ifdef PMOD_LINK
        chk(node[1].`NODE_TOP.u_config_regs.watchdog_events[9] && node[3].`NODE_TOP.u_config_regs.watchdog_events[10] &&
            node[1].u_fpga.u_link_a_phy.o_retrain_count > 0 && node[3].u_fpga.u_link_b_phy.o_retrain_count > 0,
            "Pmod PHY watchdogs on both ends of the pulled cable recorded in WDOG_EVENTS (bits 9 / 10)");
        chk(node[0].`NODE_TOP.u_config_regs.watchdog_events[10:9] == 0 && node[2].`NODE_TOP.u_config_regs.watchdog_events[10:9] == 0 &&
            node[4].`NODE_TOP.u_config_regs.watchdog_events[10:9] == 0 && node[5].`NODE_TOP.u_config_regs.watchdog_events[10:9] == 0,
            $sformatf("FPGAs on untouched cables recorded no PHY watchdog event (FPGA0 %b, FPGA2 %b, FPGA4 %b, FPGA5 %b)",
                      node[0].`NODE_TOP.u_config_regs.watchdog_events[10:9], node[2].`NODE_TOP.u_config_regs.watchdog_events[10:9],
                      node[4].`NODE_TOP.u_config_regs.watchdog_events[10:9], node[5].`NODE_TOP.u_config_regs.watchdog_events[10:9]));
`endif
        strict = 1;
        axw(STATUS, 32'h3F00);
        axw(STEPS, 32'd6);
        for (int n = 0; n < N; n++) t0[n] = ticks[n];
        er0 = core_errors();
        axw(CTRL, 32'h2);
        wait_status(3, 2000, got);
        chk(got && ticks[0] - t0[0] == 6 && ticks[4] - t0[4] == 6 && ticks[5] - t0[5] == 6, "rerun after F2 completes on all 6 FPGAs");
        chk(core_errors() == er0, "rerun after F2: every spike inside its timestep");
        axr(STATUS, v);
        chk(v[13:8] == 0, "barrier clean after recovery");

        // ===== F3. one spike frame lost whole on a cable =====
`ifndef PMOD_LINK
        $display("--- F3: a spike frame lost whole ---");
        for (int n = 0; n < N; n++) t0[n] = ticks[n];
        axw(CTRL, 32'h2);
        while (node[0].`NODE_TOP.g_barrier.u_barrier_master.current_timestep < 2) @(posedge sclk[0]);
        channel_0_xy.drop_spike_frames = 1;          // FPGA1 -> master: the next spike frame vanishes
        wait_stopped(4000);
        axr(STATUS, v);
        chk(channel_0_xy.dropped_spike_frames == 1, "the cable swallowed exactly one whole spike frame");
        chk(v[13] && !v[3] && !v[2] && v[12:8] == 0,
            $sformatf("lost frame detected: err_frame_loss, run stopped, no other error (STATUS=0x%04h)", v));
        axr(8'h34, v);
        chk(v[31:16] + 16'd1 == v[15:0], $sformatf("FRAME_CHECK: exactly one frame missing (expected %0d, received %0d)",
                                                   v[15:0], v[31:16]));
        chk(irq, "error interrupt raised to the A53");
        repeat (3000) @(posedge sclk[0]);            // let the abandoned timestep drain
        axw(STATUS, 32'h3F00);
        for (int n = 0; n < N; n++) t0[n] = ticks[n];
        er0 = core_errors();
        axw(CTRL, 32'h2);
        wait_status(3, 2000, got);
        axr(STATUS, v);
        chk(got && v[13:8] == 0 && ticks[0] - t0[0] == 6 && ticks[5] - t0[5] == 6,
            "rerun after the lost frame completes cleanly on all 6 FPGAs");
        chk(core_errors() == er0, "rerun after F3: every spike inside its timestep");
`else
        $display("--- F3 (frame lost whole) runs in the Aurora build only ---");
`endif

        // ===== 5. FPGA2+3 move to job 6 =====
        host_ctrl(OP_JOB_RELEASE, 8'd2, {32'd5, 32'd0}, 0, 1);
        host_ctrl(OP_JOB_RELEASE, 8'd3, {32'd5, 32'd0}, 0, 1);
        axw(JOB, 32'd6); axw(NODES, 32'd2); axw(STEPS, 32'd3);
        axw(CTRL, 32'h1);
        expect_landed = tot_landed + 2 * 16;
        host_load_node(2, 32'd6);
        host_load_node(3, 32'd6);
        wait_status(1, 400, got);
        chk(got, "job 6 loaded on FPGA2+3");
        for (int n = 0; n < N; n++) t0[n] = ticks[n];
        peer_mask[2] = 8'h08; peer_mask[3] = 8'h04;   // opposite sides: every spike crosses the master
        axw(CTRL, 32'h2);
        wait_status(3, 2000, got);
        chk(got && ticks[2] - t0[2] == 3 && ticks[3] - t0[3] == 3, "job 6 ran 3 timesteps on FPGA2+3");
        chk(ticks[0] == t0[0] && ticks[1] == t0[1] && ticks[4] == t0[4] && ticks[5] == t0[5], "FPGA0/1/4/5 were not ticked by job 6");

        // ===== no FSM left floating anywhere =====
        repeat (500) @(posedge sclk[0]);
        // 1 = idle in all three FSMs (0 = RESET)
        `define CONTROLLER_IDLE(K) (node[K].`NODE_TOP.u_controller.rx_state == 1 && node[K].`NODE_TOP.u_controller.tx_state == 1 && \
                                    node[K].`NODE_TOP.u_controller.tick_state == 1)
        chk(`CONTROLLER_IDLE(0) && `CONTROLLER_IDLE(1) && `CONTROLLER_IDLE(2) && `CONTROLLER_IDLE(3) &&
            `CONTROLLER_IDLE(4) && `CONTROLLER_IDLE(5), "every node controller FSM is back in idle");
        chk(node[0].`NODE_TOP.g_barrier.u_barrier_master.barrier_state == 1, "barrier FSM is back in idle");   // 1 = BARRIER_IDLE (0 = BARRIER_RESET)
`ifdef PMOD_LINK
        chk(contention == 0, "Pmod cables: no wire was ever driven from both ends");
`endif

        if (fails == 0) $display("TEST PASSED: tb_snn_system");
        else            $display("TEST FAILED: tb_snn_system (%0d failures)", fails);
        $finish;
    end

`ifdef PMOD_LINK
    initial begin #60_000_000; $display("TEST FAILED: tb_snn_system timeout"); $finish; end
`else
    initial begin #10_000_000; $display("TEST FAILED: tb_snn_system timeout"); $finish; end
`endif
endmodule
