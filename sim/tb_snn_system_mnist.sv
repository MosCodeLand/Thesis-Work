`timescale 1ns/1ps
//! tb_snn_system_mnist - the MNIST network split over 3 FPGAs, each with a real snn_neuron_core,
//! checked bit-exact against the Python golden model.
//!
//!   FPGA1 (ID 1) ==link== FPGA0 (ID 0, master) ==link== FPGA2 (ID 2)     Aurora channel models
//!   hidden 0..63           hidden 64..127 ... see below
//!
//! Partition (python snn/SNNPY/make_core_vectors.py --partition three --output-dir ../SNNTB/mnist_vectors_three):
//!   node 0: hidden neurons 0..63, node 1: hidden 64..127, node 2: the 10 output neurons.
//! Hidden spikes are broadcast (cross the master to reach node 2); output spikes go to the host.
//!
//! A53 model: barrier AXI-Lite + host DMA stream.
//!   load: JOB_ASSIGN, PKT_WR frames (consecutive addresses grouped), LOAD_END per node -> STATUS.loaded
//!   per image: PKT_WR clear to every node, one broadcast persistent PKT_SPIKE frame with the image,
//!              CTRL.start (25 timesteps), wait STATUS.finished, compare the PKT_OUT counts per class.
//! -DPMOD_LINK: every board is a complete snn_fpga_top_aup_zu3 (fabric node + core inside),
//! joined by Pmod cable models (JB -> JA) on their own 50 MHz link clocks: the board top-level test.
//! Run from the repository root. Plusargs: +IMAGES=<n> (default 3).
module tb_snn_system_mnist import snn_pkg::*;;
    localparam int    N            = 3;                                   //! FPGAs
    localparam int    TIMESTEPS    = 25;                                  //! timesteps per image
    localparam int    OUTPUT_FIRST = 912;                                 //! global ID of class 0
    localparam string VECTORS      = "snn/SNNTB/mnist_vectors_three/";    //! vector directory (cwd = repository root)

    logic rst = 1;                                                        //! reset, all FPGAs
    logic uclk = 0;                                                       //! link user clock
    always #3.1 uclk = ~uclk;
    logic [N-1:0] sclk = '0;                                              //! per-FPGA system clocks (unrelated)
    always #2.0 sclk[0] = ~sclk[0];
    always #2.2 sclk[1] = ~sclk[1];
    always #1.8 sclk[2] = ~sclk[2];

    // link PHY ports, index n*2+p (p: 0 = link A, 1 = link B)
    logic [63:0] ptx_d [2*N];  logic [7:0] ptx_k [2*N];  logic ptx_l [2*N], ptx_v [2*N], ptx_r [2*N];  //! PHY TX
    logic [63:0] prx_d [2*N];  logic [7:0] prx_k [2*N];  logic prx_l [2*N], prx_v [2*N];               //! PHY RX
    logic        pup [2*N], prq [2*N];                                                                  //! channel up, reset request
    logic [1:0]  cable_up = 2'b00;                                        //! cables plugged in

`ifdef PMOD_LINK
    // per board, per Pmod (n*2+p): pads. cable 0: FPGA1.JB (3) <-> FPGA0.JA (0), cable 1: FPGA0.JB (1) <-> FPGA2.JA (4)
    logic [7:0]   pi [2*N], po [2*N], poe [2*N];                          //! Pmod pad in / out / output enable
    logic [N-1:0] lclk = '0;                                              //! per-board 50 MHz link clocks (slightly different)
    always #10.000 lclk[0] = ~lclk[0];
    always #10.003 lclk[1] = ~lclk[1];
    always #9.997  lclk[2] = ~lclk[2];
    logic [1:0]   contention;                                             //! both cable ends driving one wire
    pmod_cable_model #(.D0(0.3)) u_cable_0 (.i_ok(cable_up[0]), .i_xo(po[3]), .i_xoe(poe[3]), .i_yo(po[0]), .i_yoe(poe[0]),
                                            .o_xi(pi[3]), .o_yi(pi[0]), .o_contention(contention[0]));
    pmod_cable_model #(.D0(0.5)) u_cable_1 (.i_ok(cable_up[1]), .i_xo(po[1]), .i_xoe(poe[1]), .i_yo(po[4]), .i_yoe(poe[4]),
                                            .o_xi(pi[1]), .o_yi(pi[4]), .o_contention(contention[1]));
    assign pi[2] = poe[2] & po[2];                                         // unplugged Pmods: pull-downs
    assign pi[5] = poe[5] & po[5];
`else
    // cable 0: FPGA1.B (3) <-> FPGA0.A (0)   cable 1: FPGA0.B (1) <-> FPGA2.A (4)
    aurora_channel_model #(.LATENCY_CYCLES(20), .RANDOM_SEED(11)) channel_0_xy (
        .i_user_clk(uclk), .i_channel_up(cable_up[0]),
        .i_tx_tdata(ptx_d[3]), .i_tx_tkeep(ptx_k[3]), .i_tx_tlast(ptx_l[3]), .i_tx_tvalid(ptx_v[3]), .o_tx_tready(ptx_r[3]),
        .o_rx_tdata(prx_d[0]), .o_rx_tkeep(prx_k[0]), .o_rx_tlast(prx_l[0]), .o_rx_tvalid(prx_v[0]));
    aurora_channel_model #(.LATENCY_CYCLES(20), .RANDOM_SEED(12)) channel_0_yx (
        .i_user_clk(uclk), .i_channel_up(cable_up[0]),
        .i_tx_tdata(ptx_d[0]), .i_tx_tkeep(ptx_k[0]), .i_tx_tlast(ptx_l[0]), .i_tx_tvalid(ptx_v[0]), .o_tx_tready(ptx_r[0]),
        .o_rx_tdata(prx_d[3]), .o_rx_tkeep(prx_k[3]), .o_rx_tlast(prx_l[3]), .o_rx_tvalid(prx_v[3]));
    aurora_channel_model #(.LATENCY_CYCLES(20), .RANDOM_SEED(13)) channel_1_xy (
        .i_user_clk(uclk), .i_channel_up(cable_up[1]),
        .i_tx_tdata(ptx_d[1]), .i_tx_tkeep(ptx_k[1]), .i_tx_tlast(ptx_l[1]), .i_tx_tvalid(ptx_v[1]), .o_tx_tready(ptx_r[1]),
        .o_rx_tdata(prx_d[4]), .o_rx_tkeep(prx_k[4]), .o_rx_tlast(prx_l[4]), .o_rx_tvalid(prx_v[4]));
    aurora_channel_model #(.LATENCY_CYCLES(20), .RANDOM_SEED(14)) channel_1_yx (
        .i_user_clk(uclk), .i_channel_up(cable_up[1]),
        .i_tx_tdata(ptx_d[4]), .i_tx_tkeep(ptx_k[4]), .i_tx_tlast(ptx_l[4]), .i_tx_tvalid(ptx_v[4]), .o_tx_tready(ptx_r[4]),
        .o_rx_tdata(prx_d[1]), .o_rx_tkeep(prx_k[1]), .o_rx_tlast(prx_l[1]), .o_rx_tvalid(prx_v[1]));
    assign pup[0] = cable_up[0]; assign pup[3] = cable_up[0];
    assign pup[1] = cable_up[1]; assign pup[4] = cable_up[1];
    // unconnected ports: FPGA1.A (2), FPGA2.B (5)
    assign pup[2] = 1'b0; assign prx_v[2] = 1'b0; assign prx_d[2] = '0; assign prx_k[2] = 8'hFF; assign prx_l[2] = 1'b0; assign ptx_r[2] = 1'b0;
    assign pup[5] = 1'b0; assign prx_v[5] = 1'b0; assign prx_d[5] = '0; assign prx_k[5] = 8'hFF; assign prx_l[5] = 1'b0; assign ptx_r[5] = 1'b0;
`endif

    // status per FPGA
    logic [7:0] nid [N], nnum [N];                                        //! node ID, node count
    logic       edone [N];                                                //! enumeration done

    // host (master only)
    logic [63:0] hi_d = 0, ho_d;                                          //! host in / out data
    logic        hi_l = 0, hi_v = 0, hi_r, ho_l, ho_u, ho_v, ho_r = 0;    //! host stream handshakes
    // barrier AXI-Lite (master only)
    logic [7:0]  b_awaddr = 0, b_araddr = 0;                              //! barrier addresses
    logic        b_awvalid = 0, b_wvalid = 0, b_bready = 0, b_arvalid = 0, b_rready = 0;  //! barrier handshakes
    logic [31:0] b_wdata = 0, b_rdata;                                    //! barrier data
    logic        b_awready, b_wready, b_bvalid, b_arready, b_rvalid;      //! barrier handshakes

    genvar g;
    generate
        for (g = 0; g < N; g++) begin : node
            logic [63:0] ci_d, co_d, wa, wd, hod;                         // core and weight port signals
            logic        ci_l, ci_u, ci_v, ci_r, co_l, co_v, co_r, tick, tick_done, wv, wrdy, widle;
            logic        hol, hou, hov, hir;
            logic [31:0] tick_t, cur_t, rdata;
            logic        awready, wready, bvalid, arready, rvalid;

`ifdef PMOD_LINK
            snn_fpga_top_aup_zu3 #(.IS_MASTER(g == 0), .MAX_NEURONS(128), .WEIGHT_DEPTH(65536)) u_fpga (
                .i_rst(rst), .i_sys_clk(sclk[g]), .i_link_clk(lclk[g]),
                .i_pmod_a_pin_in(pi[2*g]), .o_pmod_a_pin_out(po[2*g]), .o_pmod_a_pin_output_enable(poe[2*g]),
                .i_pmod_b_pin_in(pi[2*g+1]), .o_pmod_b_pin_out(po[2*g+1]), .o_pmod_b_pin_output_enable(poe[2*g+1]),
                .i_link_role_swap(2'b00), .o_link_status(),
                .i_s_axi_cfg_awaddr(8'd0), .i_s_axi_cfg_awvalid(1'b0), .o_s_axi_cfg_awready(),
                .i_s_axi_cfg_wdata(32'd0), .i_s_axi_cfg_wstrb(4'hF), .i_s_axi_cfg_wvalid(1'b0), .o_s_axi_cfg_wready(),
                .o_s_axi_cfg_bresp(), .o_s_axi_cfg_bvalid(), .i_s_axi_cfg_bready(1'b1),
                .i_s_axi_cfg_araddr(8'd0), .i_s_axi_cfg_arvalid(1'b0), .o_s_axi_cfg_arready(), .o_s_axi_cfg_rdata(),
                .o_s_axi_cfg_rresp(), .o_s_axi_cfg_rvalid(), .i_s_axi_cfg_rready(1'b1),
                .i_s_axi_bar_awaddr(b_awaddr), .i_s_axi_bar_awvalid(g == 0 ? b_awvalid : 1'b0), .o_s_axi_bar_awready(awready),
                .i_s_axi_bar_wdata(b_wdata), .i_s_axi_bar_wstrb(4'hF), .i_s_axi_bar_wvalid(g == 0 ? b_wvalid : 1'b0),
                .o_s_axi_bar_wready(wready), .o_s_axi_bar_bresp(), .o_s_axi_bar_bvalid(bvalid), .i_s_axi_bar_bready(b_bready),
                .i_s_axi_bar_araddr(b_araddr), .i_s_axi_bar_arvalid(g == 0 ? b_arvalid : 1'b0), .o_s_axi_bar_arready(arready),
                .o_s_axi_bar_rdata(rdata), .o_s_axi_bar_rresp(), .o_s_axi_bar_rvalid(rvalid), .i_s_axi_bar_rready(b_rready),
                .o_irq(),
                .i_host_in_tdata(hi_d), .i_host_in_tlast(hi_l), .i_host_in_tvalid(g == 0 ? hi_v : 1'b0), .o_host_in_tready(hir),
                .o_host_out_tdata(hod), .o_host_out_tlast(hol), .o_host_out_tuser(hou), .o_host_out_tvalid(hov),
                .i_host_out_tready(g == 0 ? ho_r : 1'b1),
                .i_enumeration_start(1'b0),
                .o_node_id(nid[g]), .o_num_nodes(nnum[g]), .o_enumeration_done(edone[g]), .o_link_up(),
                .o_route_dropped_frame_count(), .o_watchdog_event_pulses(),
                .o_core_dropped_frame_count(), .o_core_send_watchdog_pulse(), .o_core_config_error());
`else
            snn_node_top #(.IS_MASTER(g == 0), .NEURON_CAPACITY(32'd128), .SYNAPSE_CAPACITY(32'd65536),
                           .AUTO_ENUMERATION_DELAY_CYCLES(3000), .LINK_WATCHDOG_CYCLES(200000),
                           .TICK_WATCHDOG_CYCLES(2000000)) u_fpga (
                .i_rst(rst), .i_sys_clk(sclk[g]),
                .i_link_a_user_clk(uclk), .i_link_a_phy_channel_up(pup[2*g]),
                .o_link_a_phy_tx_tdata(ptx_d[2*g]), .o_link_a_phy_tx_tkeep(ptx_k[2*g]), .o_link_a_phy_tx_tlast(ptx_l[2*g]),
                .o_link_a_phy_tx_tvalid(ptx_v[2*g]), .i_link_a_phy_tx_tready(ptx_r[2*g]),
                .i_link_a_phy_rx_tdata(prx_d[2*g]), .i_link_a_phy_rx_tkeep(prx_k[2*g]), .i_link_a_phy_rx_tlast(prx_l[2*g]),
                .i_link_a_phy_rx_tvalid(prx_v[2*g]), .o_link_a_reset_request(prq[2*g]),
                .i_link_b_user_clk(uclk), .i_link_b_phy_channel_up(pup[2*g+1]),
                .o_link_b_phy_tx_tdata(ptx_d[2*g+1]), .o_link_b_phy_tx_tkeep(ptx_k[2*g+1]), .o_link_b_phy_tx_tlast(ptx_l[2*g+1]),
                .o_link_b_phy_tx_tvalid(ptx_v[2*g+1]), .i_link_b_phy_tx_tready(ptx_r[2*g+1]),
                .i_link_b_phy_rx_tdata(prx_d[2*g+1]), .i_link_b_phy_rx_tkeep(prx_k[2*g+1]), .i_link_b_phy_rx_tlast(prx_l[2*g+1]),
                .i_link_b_phy_rx_tvalid(prx_v[2*g+1]), .o_link_b_reset_request(prq[2*g+1]),
                .i_phy_watchdog_toggles(2'b00),
                .i_s_axi_cfg_awaddr(8'd0), .i_s_axi_cfg_awvalid(1'b0), .o_s_axi_cfg_awready(),
                .i_s_axi_cfg_wdata(32'd0), .i_s_axi_cfg_wstrb(4'hF), .i_s_axi_cfg_wvalid(1'b0), .o_s_axi_cfg_wready(),
                .o_s_axi_cfg_bresp(), .o_s_axi_cfg_bvalid(), .i_s_axi_cfg_bready(1'b1),
                .i_s_axi_cfg_araddr(8'd0), .i_s_axi_cfg_arvalid(1'b0), .o_s_axi_cfg_arready(), .o_s_axi_cfg_rdata(),
                .o_s_axi_cfg_rresp(), .o_s_axi_cfg_rvalid(), .i_s_axi_cfg_rready(1'b1),
                .i_s_axi_bar_awaddr(b_awaddr), .i_s_axi_bar_awvalid(g == 0 ? b_awvalid : 1'b0), .o_s_axi_bar_awready(awready),
                .i_s_axi_bar_wdata(b_wdata), .i_s_axi_bar_wstrb(4'hF), .i_s_axi_bar_wvalid(g == 0 ? b_wvalid : 1'b0),
                .o_s_axi_bar_wready(wready), .o_s_axi_bar_bresp(), .o_s_axi_bar_bvalid(bvalid), .i_s_axi_bar_bready(b_bready),
                .i_s_axi_bar_araddr(b_araddr), .i_s_axi_bar_arvalid(g == 0 ? b_arvalid : 1'b0), .o_s_axi_bar_arready(arready),
                .o_s_axi_bar_rdata(rdata), .o_s_axi_bar_rresp(), .o_s_axi_bar_rvalid(rvalid), .i_s_axi_bar_rready(b_rready),
                .o_irq(),
                .o_core_in_tdata(ci_d), .o_core_in_tlast(ci_l), .o_core_in_tuser(ci_u), .o_core_in_tvalid(ci_v), .i_core_in_tready(ci_r),
                .i_core_out_tdata(co_d), .i_core_out_tlast(co_l), .i_core_out_tvalid(co_v), .o_core_out_tready(co_r),
                .o_core_tick_pulse(tick), .o_core_tick_timestep(tick_t), .i_core_tick_done(tick_done), .i_core_timestep(cur_t),
                .o_weight_write_valid(wv), .o_weight_write_addr(wa), .o_weight_write_data(wd),
                .i_weight_write_ready(wrdy), .i_weight_memory_idle(widle),
                .i_host_in_tdata(hi_d), .i_host_in_tlast(hi_l), .i_host_in_tvalid(g == 0 ? hi_v : 1'b0), .o_host_in_tready(hir),
                .o_host_out_tdata(hod), .o_host_out_tlast(hol), .o_host_out_tuser(hou), .o_host_out_tvalid(hov),
                .i_host_out_tready(g == 0 ? ho_r : 1'b1),
                .i_enumeration_start(1'b0),
                .o_node_id(nid[g]), .o_num_nodes(nnum[g]), .o_enumeration_done(edone[g]), .o_link_up(),
                .o_route_dropped_frame_count(), .o_watchdog_event_pulses());

            snn_neuron_core #(.MAX_NEURONS(128), .WEIGHT_DEPTH(65536)) u_core (
                .i_clk(sclk[g]), .i_rst(rst), .i_node_id(nid[g]),
                .i_core_in_tdata(ci_d), .i_core_in_tlast(ci_l), .i_core_in_tuser(ci_u), .i_core_in_tvalid(ci_v), .o_core_in_tready(ci_r),
                .o_core_out_tdata(co_d), .o_core_out_tlast(co_l), .o_core_out_tvalid(co_v), .i_core_out_tready(co_r),
                .i_core_tick_pulse(tick), .i_core_tick_timestep(tick_t), .o_core_tick_done(tick_done), .o_core_timestep(cur_t),
                .i_weight_write_valid(wv), .i_weight_write_addr(wa), .i_weight_write_data(wd),
                .o_weight_write_ready(wrdy), .o_weight_memory_idle(widle),
                .o_dropped_frame_count(), .o_send_watchdog_pulse(), .o_config_error());
`endif

            if (g == 0) begin : m
                assign hi_r = hir; assign ho_d = hod; assign ho_l = hol; assign ho_u = hou; assign ho_v = hov;
                assign b_awready = awready; assign b_wready = wready; assign b_bvalid = bvalid;
                assign b_arready = arready; assign b_rvalid = rvalid; assign b_rdata = rdata;
            end
        end
    endgenerate

    // ---------------- A53 model: AXI-Lite to the barrier ----------------
    localparam logic [7:0] CTRL = 8'h00, JOB = 8'h04, NODES = 8'h08, STEPS = 8'h0C, TMO = 8'h10, STATUS = 8'h14;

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

    // ---------------- A53 model: host DMA stream ----------------
    task automatic hsend(input logic [63:0] d, input logic l);
        @(posedge sclk[0]); #0.5;
        hi_d = d; hi_l = l; hi_v = 1;
        @(posedge sclk[0]);
        while (!hi_r) @(posedge sclk[0]);
        #0.5 hi_v = 0;
    endtask

    task automatic host_ctrl(input logic [7:0] op, input logic [7:0] dst, input logic [63:0] p0, input logic [63:0] p1, input int len);
        hsend(mk_ctrl(op, 1'b0, dst, 8'd0, 8'(len), 24'd0), len == 0);
        if (len >= 1) hsend(p0, len == 1);
        if (len >= 2) hsend(p1, 1'b1);
    endtask

    logic [127:0] load_words [20000];                                     //! {address, data} of the node being loaded
    logic [31:0]  input_words [1000 * 800];                               //! per image: count, pixel IDs
    logic [15:0]  golden_counts [1000 * 10];                              //! expected class counts
    logic [3:0]   labels [1000];                                          //! true labels

    //! PKT_WR image of one node; runs of consecutive addresses share a frame (up to 254 data beats)
    task automatic host_load_node(input int n, input logic [31:0] job);
        int i, run;
        $readmemh($sformatf("%score_load_node%0d.hex", VECTORS, n), load_words);
        host_ctrl(OP_JOB_ASSIGN, 8'(n), {job, 32'd64}, {32'd65536, 32'd0}, 2);
        i = 0;
        while (load_words[i] !== {128{1'b1}}) begin
            run = 1;
            while (run < 254 && load_words[i + run] !== {128{1'b1}} &&
                   load_words[i + run][127:64] == load_words[i][127:64] + 64'(8 * run)) run++;
            hsend(mk_hdr(PKT_WR, 8'(n), 8'd0, 8'(run + 1), 32'd0), 1'b0);
            hsend(load_words[i][127:64], 1'b0);
            for (int k = 0; k < run; k++) hsend(load_words[i + k][63:0], k == run - 1);
            i += run;
        end
        host_ctrl(OP_LOAD_END, 8'(n), {job, 32'd0}, 64'd0, 1);
        $display("%t: node %0d loaded (%0d words)", $time, n, i);
    endtask

    // ---------------- host output collector ----------------
    int        class_counts [10];                                         //! PKT_OUT spikes per class, this image
    integer    out_seed = 4242;                                       //! random seed, host ready
    int        out_errors = 0;                                            //! malformed output frames
    int        out_beats_left = 0;                                        //! payload beats left in the current output frame
    snn_hdr_t  out_header;                                                //! current output frame header
    always @(posedge sclk[0]) begin : host_output_collector
        ho_r <= ({$random(out_seed)} % 3) != 0;
        if (ho_v && ho_r) begin
            if (ho_u) begin out_errors++; out_beats_left = 0; end
            else if (out_beats_left == 0) begin
                out_header = ho_d;
                if (out_header.ptype != PKT_OUT || out_header.src != 8'd2) out_errors++;
                out_beats_left = out_header.len;
            end else begin
                out_beats_left--;
                for (int e = 0; e < 2; e++)
                    if (ho_d[32*e + 31]) begin
                        if (ho_d[32*e +: 31] >= OUTPUT_FIRST && ho_d[32*e +: 31] < OUTPUT_FIRST + 10)
                            class_counts[ho_d[32*e +: 31] - OUTPUT_FIRST]++;
                        else out_errors++;
                    end
            end
        end
    end

    // ---------------- test ----------------
    int fails = 0;                                                        //! failed checks
    task automatic chk(input bit c, input string m);
        if (!c) begin fails++; $display("%t FAIL %s", $time, m); end
        else $display("ok   %s", m);
    endtask

    //! After a run: waits for the last output frames, compares the class counts with the golden model
    task automatic check_image(input int image, inout int mismatches, inout int correct);
        int prediction;
        repeat (500) @(posedge sclk[0]);                             // last output frames reach the host
        prediction = 0;
        for (int c = 0; c < 10; c++) begin
            if (class_counts[c] != golden_counts[10 * image + c]) begin
                $display("ERROR: image %0d class %0d: RTL %0d spikes, golden %0d", image, c, class_counts[c],
                         golden_counts[10 * image + c]);
                mismatches++;
            end
            if (class_counts[c] > class_counts[prediction]) prediction = c;
        end
        if (prediction == labels[image]) correct++;
        $display("%t: image %0d: label %0d predicted %0d", $time, image, labels[image], prediction);
    endtask

    //! Replays a command file recorded by sw/snn_host/sim/snn_host_record.c (the real A53 host code)
    task automatic replay_host_script(input string path, output int images, inout int mismatches, inout int correct);
        int          fd, beats, polls, image, max_polls;
        string       command;
        logic [31:0] offset, value, mask, v;
        logic [63:0] beat;
        images = 0;
        fd = $fopen(path, "r");
        if (fd == 0) begin $display("ERROR: cannot open host script %s", path); mismatches++; return; end
        while ($fscanf(fd, "%s", command) == 1) begin
            if (command == "W") begin                                // barrier register write
                void'($fscanf(fd, "%h %h", offset, value));
                axw(offset[7:0], value);
            end else if (command == "S") begin                       // wait for a STATUS bit
                void'($fscanf(fd, "%h %d", mask, max_polls));
                polls = 0;
                do begin
                    axr(STATUS, v); polls++;
                    if ((v & mask) == 0) repeat (200) @(posedge sclk[0]);
                end while ((v & mask) == 0 && polls < max_polls);
                if ((v & mask) == 0 || v[12:8] != 0) begin
                    $display("ERROR: host script: STATUS %h after waiting for %h", v, mask); mismatches++;
                end
            end else if (command == "F") begin                       // host DMA frame
                void'($fscanf(fd, "%d", beats));
                for (int k = 0; k < beats; k++) begin
                    void'($fscanf(fd, "%h", beat));
                    hsend(beat, k == beats - 1);
                end
            end else if (command == "R") begin                       // start counting an image
                void'($fscanf(fd, "%d", image));
                for (int c = 0; c < 10; c++) class_counts[c] = 0;
            end else if (command == "C") begin                       // compare an image
                void'($fscanf(fd, "%d", image));
                check_image(image, mismatches, correct);
                images++;
            end else begin
                $display("ERROR: host script: unknown command %s", command); mismatches++;
            end
        end
        $fclose(fd);
    endtask

    initial begin : stimulus
        logic [31:0] v;
        int images, word, count, sent, frame, prediction, correct, mismatches, polls;
        logic [31:0] entry [2];
        string       host_script;
        images = 3;
        if ($value$plusargs("IMAGES=%d", images)) ;
        $readmemh({VECTORS, "input_spikes.hex"}, input_words);
        $readmemh({VECTORS, "golden_pipelined.hex"}, golden_counts);
        $readmemh({VECTORS, "labels.hex"}, labels);

        #100 rst = 0;
        #1000 cable_up[0] = 1;
        #1500 cable_up[1] = 1;
        while (!(edone[0] && edone[1] && edone[2])) @(posedge sclk[0]);
        #2000;
        chk(nid[0] == 0 && nid[1] == 1 && nid[2] == 2 && nnum[0] == 3, "chain enumerated: FPGA1 (1) - master (0) - FPGA2 (2)");

        correct = 0; mismatches = 0;
        if ($value$plusargs("HOST_SCRIPT=%s", host_script)) begin
        // ---- the real host code (sw/snn_host) drives the system ----
        $display("replaying host script %s", host_script);
        replay_host_script(host_script, images, mismatches, correct);
        chk(images > 0, "host script ran at least one image");
        end else begin
        // ---- load the three cores ----
        axw(JOB, 32'd1); axw(NODES, 32'd3); axw(STEPS, 32'(TIMESTEPS)); axw(TMO, 32'd4000000);
        axw(CTRL, 32'h1);
        for (int n = 0; n < N; n++) host_load_node(n, 32'd1);
        polls = 0;
        do begin axr(STATUS, v); polls++; repeat (50) @(posedge sclk[0]); end while (!v[1] && polls < 2000);
        chk(v[1], "all 3 cores acknowledged their weights: loaded");

        // ---- inference ----
        word = 0;
        for (int image = 0; image < images; image++) begin
            for (int n = 0; n < N; n++) begin                        // clear every core
                hsend(mk_hdr(PKT_WR, 8'(n), 8'd0, 8'd2, 32'd0), 1'b0);
                hsend(core_address(CORE_REGION_REGISTERS, CORE_REG_CONTROL), 1'b0);
                hsend(64'd1, 1'b1);
            end
            count = input_words[word]; word++;                       // image -> one broadcast persistent frame (or more)
            sent = 0;
            while (sent < count) begin
                frame = (count - sent > 510) ? 510 : count - sent;
                hsend(mk_hdr(PKT_SPIKE, NODE_BROADCAST, 8'd0, 8'((frame + 1) / 2), 32'd0) | (64'd1 << (56 + FLAG_PERSISTENT)), 1'b0);
                for (int b = 0; b < (frame + 1) / 2; b++) begin
                    for (int e = 0; e < 2; e++)
                        entry[e] = (2 * b + e < frame) ? {1'b1, input_words[word + sent + 2 * b + e][30:0]} : 32'd0;
                    hsend({entry[1], entry[0]}, b == (frame + 1) / 2 - 1);
                end
                sent += frame;
            end
            word += count;
            for (int c = 0; c < 10; c++) class_counts[c] = 0;
            axw(CTRL, 32'h2);                                         // start: 25 timesteps
            polls = 0;
            do begin axr(STATUS, v); polls++; repeat (200) @(posedge sclk[0]); end while (!v[3] && polls < 20000);
            if (!v[3] || v[11:8] != 0) begin $display("ERROR: image %0d: run did not finish cleanly, STATUS %h", image, v); mismatches++; end
            check_image(image, mismatches, correct);
        end
        end
        chk(mismatches == 0, $sformatf("%0d images: every class count equals the golden model (3 FPGAs, spikes across the master)", images));
        chk(out_errors == 0, "every host output frame is a well-formed PKT_OUT from FPGA2");
        $display("%0d/%0d predictions correct", correct, images);
        if (fails == 0) $display("TEST PASSED");
        else            $display("TEST FAILED: %0d checks failed", fails);
        $finish;
    end
endmodule
