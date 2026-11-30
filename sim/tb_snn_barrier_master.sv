// ---------------------------------------------------------------------------
// tb_snn_barrier_master
// Drives the barrier over AXI-Lite like the A53 would, and plays the part of
// the nodes (LOAD_ACK / DONE events). Checks:
//   * start is refused until every node has acknowledged its weights
//   * duplicate / wrong-job / stale messages are flagged, not counted
//   * TICK(t+1) is never issued before DONE(t) from every node
//   * exactly NUM_TIMESTEPS ticks, finished + irq, re-run without reload
//   * step mode pauses after each timestep until continue
//   * timeout and abort
// Faults:
//   * a node reports a bad weight load (LOAD_ACK error flag) -> not loaded,
//     start refused, FAIL_SRC names the node
//   * a node reports a failed timestep (DONE error flag) -> run stopped,
//     err_node_fail, FAIL_SRC names the node; a rerun then succeeds
//   * a node never acknowledges its load -> watchdog (TIMEOUT) in LOADING
//   * illegal FSM encoding -> BARRIER_RESET -> idle (registers reset), flagged,
//     next run works after software re-programs the job
// Lost-frame check (every automatic DONE carries frame counts: node n sends
// n+1 unicast spike frames, node 0 one broadcast, node 2 one PKT_OUT frame
// per timestep; node 0 reports every reception):
//   * a spike frame lost in timestep 1 -> err_frame_loss at the end of
//     timestep 2, run stopped, FRAME_CHECK shows expected / received
//   * a PKT_OUT frame that never reaches the host -> err_frame_loss
//   * timestep 0's receptions (leftovers from before the run) are not checked
//   * CTRL.frame_check_off disables the check
// ---------------------------------------------------------------------------
`timescale 1ns/1ps
module tb_snn_barrier_master import snn_pkg::*;;
    logic clk = 0, rst = 1;
    always #5 clk = ~clk;

    logic [7:0]  awaddr = 0, araddr = 0;
    logic        awvalid = 0, wvalid = 0, bready = 0, arvalid = 0, rready = 0;
    logic [31:0] wdata = 0;
    logic [3:0]  wstrb = 4'hF;
    logic        awready, wready, bvalid, arready, rvalid;
    logic [1:0]  bresp, rresp;
    logic [31:0] rdata;

    logic        tick_valid, tick_ready = 0;
    logic [31:0] tick_job_id, tick_timestep;
    logic        event_valid = 0, event_error = 0;
    logic [7:0]  event_opcode = 0, event_source_node = 0;
    logic [31:0] event_job_id = 0, event_value = 0;
    logic [63:0] event_frame_counts = 0;
    logic        host_out_frame_pulse = 0;
    logic        irq, watchdog_event_pulse;

    snn_barrier_master dut (
        .i_clk(clk), .i_rst(rst),
        .i_s_axi_awaddr(awaddr), .i_s_axi_awvalid(awvalid), .o_s_axi_awready(awready),
        .i_s_axi_wdata(wdata), .i_s_axi_wstrb(wstrb), .i_s_axi_wvalid(wvalid), .o_s_axi_wready(wready),
        .o_s_axi_bresp(bresp), .o_s_axi_bvalid(bvalid), .i_s_axi_bready(bready),
        .i_s_axi_araddr(araddr), .i_s_axi_arvalid(arvalid), .o_s_axi_arready(arready),
        .o_s_axi_rdata(rdata), .o_s_axi_rresp(rresp), .o_s_axi_rvalid(rvalid), .i_s_axi_rready(rready),
        .o_tick_valid(tick_valid), .i_tick_ready(tick_ready), .o_tick_job_id(tick_job_id), .o_tick_timestep(tick_timestep),
        .i_event_valid(event_valid), .i_event_opcode(event_opcode), .i_event_source_node(event_source_node),
        .i_event_job_id(event_job_id), .i_event_value(event_value), .i_event_error(event_error),
        .i_event_frame_counts(event_frame_counts), .i_host_out_frame_pulse(host_out_frame_pulse),
        .o_irq(irq), .o_watchdog_event_pulse(watchdog_event_pulse));

    // ---------------- AXI-Lite master ----------------
    task automatic axw(input logic [7:0] a, input logic [31:0] d);
        bit aw_done, w_done;
        aw_done = 0; w_done = 0;
        #1 awaddr = a; wdata = d; wstrb = 4'hF; awvalid = 1; wvalid = 1;
        while (!(aw_done && w_done)) begin
            @(posedge clk);
            if (awvalid && awready) aw_done = 1;
            if (wvalid && wready)   w_done  = 1;
            #1; if (aw_done) awvalid = 0; if (w_done) wvalid = 0;
        end
        bready = 1;
        @(posedge clk); while (!bvalid) @(posedge clk);
        #1 bready = 0;
    endtask

    task automatic axr(input logic [7:0] a, output logic [31:0] d);
        #1 araddr = a; arvalid = 1;
        @(posedge clk); while (!arready) @(posedge clk);
        #1 arvalid = 0; rready = 1;
        @(posedge clk); while (!rvalid) @(posedge clk);
        d = rdata;
        #1 rready = 0;
    endtask

    localparam logic [7:0] CTRL = 8'h00, JOB = 8'h04, NODES = 8'h08, STEPS = 8'h0C,
                           TMO = 8'h10, STATUS = 8'h14, CUR_T = 8'h18, ACKS = 8'h1C, IRQEN = 8'h28;

    int fails = 0;
    task automatic chk(input bit c, input string m);
        if (!c) begin fails++; $display("%t FAIL %s", $time, m); end
        else $display("ok   %s", m);
    endtask

    logic [31:0] v;
    task automatic status_is(input logic [31:0] mask, input logic [31:0] expv, input string m);
        axr(STATUS, v);
        chk((v & mask) == expv, $sformatf("%s (STATUS=0x%03h)", m, v));
    endtask

    // ---------------- node events ----------------
    task automatic send_event(input logic [7:0] op, input logic [7:0] src, input logic [31:0] job, input logic [31:0] val,
                      input logic err = 1'b0, input logic [63:0] counts = 64'd0);
        @(posedge clk); #1;
        event_valid = 1; event_opcode = op; event_source_node = src; event_job_id = job; event_value = val; event_error = err;
        event_frame_counts = counts;
        @(posedge clk); #1 event_valid = 0; event_error = 0; event_frame_counts = 0;
    endtask

    task automatic pulse_host_out();
        @(posedge clk); #1 host_out_frame_pulse = 1;
        @(posedge clk); #1 host_out_frame_pulse = 0;
    endtask

    // frame counts of the automatic DONE(t) of node n (see the header):
    // deliveries per timestep = 1 + 2 + 3 unicast + 1 broadcast x 3 nodes = 9
    int spike_loss_t = -1;                 // node 0 reports one reception less at the end of this timestep
    int out_loss_t   = -1;                 // node 2's PKT_OUT frame of this timestep never reaches the host
    function automatic logic [63:0] auto_counts(input int n, input int t);
        logic [15:0] received;
        received = (n != 0) ? 16'd0 : (t == 0) ? 16'd5 : (t == spike_loss_t) ? 16'd8 : 16'd9;
        return {(n == 2) ? 16'd1 : 16'd0, (n == 0) ? 16'd1 : 16'd0, 16'(n + 1), received};
    endfunction

    // ---------------- tick monitor + automatic node responder ----------------
    // Records every TICK. When auto_nodes > 0, answers each TICK with DONE
    // from nodes 0..auto_nodes-1, spread out over time.
    int     ticks_seen = 0;
    int     tick_log [64];
    int     dones_sent_for [64];
    int     order_errors = 0;
    int     auto_nodes = 0;
    int     fail_node = -1, fail_t = -1;   // make one node report a failed timestep
    logic [31:0] auto_job = 0;
    integer seed = 5;

    always @(posedge clk) begin
        tick_ready <= ({$random(seed)} % 3) != 0;
        if (tick_valid && tick_ready) begin
            if (tick_timestep > 0 && dones_sent_for[tick_timestep - 1] < auto_nodes && auto_nodes > 0) order_errors++;
            if (ticks_seen < 64) tick_log[ticks_seen] = tick_timestep;
            ticks_seen++;
        end
    end

    initial begin
        for (int k = 0; k < 64; k++) dones_sent_for[k] = 0;
    end

    // responder process
    int resp_t;
    initial begin
        forever begin
            @(posedge clk);
            if (auto_nodes > 0 && tick_valid && tick_ready) begin
                resp_t = tick_timestep;
                fork
                    begin : responder
                        int tt;
                        tt = resp_t;
                        for (int n = auto_nodes - 1; n >= 0; n--) begin
                            repeat (3 + {$random(seed)} % 10) @(posedge clk);
                            dones_sent_for[tt]++;
                            if (n == 2 && tt != out_loss_t) pulse_host_out();   // its PKT_OUT frame arrives first
                            send_event(OP_DONE, 8'(n), auto_job, tt, (n == fail_node && tt == fail_t), auto_counts(n, tt));
                        end
                    end
                join_none
            end
        end
    end

    task automatic wait_status_bit(input int bitn, input int max_cycles, output bit ok);
        ok = 0;
        for (int k = 0; k < max_cycles / 10 && !ok; k++) begin
            axr(STATUS, v);
            if (v[bitn]) ok = 1;
            else repeat (5) @(posedge clk);
        end
    endtask

    bit got;
    initial begin
        repeat (3) @(posedge clk);
        #1 rst = 0;

        status_is(32'h1F1F, 32'h0, "reset values: STATUS all clear (no error flagged by reset)");
        axw(JOB, 32'd7); axw(NODES, 32'd3); axw(STEPS, 32'd4); axw(TMO, 32'd0); axw(IRQEN, 32'h7);

        // ---------- start before loading is refused ----------
        axw(CTRL, 32'h2);
        status_is(32'h106, 32'h100, "start before arm refused (err_start_early, not running)");
        axw(STATUS, 32'h700);          // W1C errors

        // ---------- load barrier ----------
        axw(CTRL, 32'h1);
        status_is(32'h3, 32'h1, "armed: loading=1 loaded=0");
        send_event(OP_LOAD_ACK, 8'd1, 32'd7, 0);
        send_event(OP_LOAD_ACK, 8'd1, 32'd7, 0);          // duplicate
        send_event(OP_LOAD_ACK, 8'd2, 32'd8, 0);          // wrong job
        axr(ACKS, v);
        chk(v == 1, "duplicate and wrong-job LOAD_ACKs not counted");
        status_is(32'h403, 32'h401, "still loading, err_unexpected set");
        axw(CTRL, 32'h2);
        status_is(32'h104, 32'h100, "start while loading refused");
        axw(STATUS, 32'h700);
        send_event(OP_LOAD_ACK, 8'd0, 32'd7, 0);
        send_event(OP_LOAD_ACK, 8'd2, 32'd7, 0);
        status_is(32'h3, 32'h2, "all 3 nodes acknowledged: loaded=1");

        // ---------- full run ----------
        auto_nodes = 3; auto_job = 32'd7;
        axw(CTRL, 32'h2);
        wait_status_bit(3, 20000, got);
        chk(got, "run finished");
        chk(irq, "irq raised on finish");
        axr(CUR_T, v);
        chk(v == 4, "CUR_T = 4 after 4 timesteps");
        chk(ticks_seen == 4 && tick_log[0] == 0 && tick_log[1] == 1 && tick_log[2] == 2 && tick_log[3] == 3,
            "exactly TICK 0,1,2,3 issued");
        chk(order_errors == 0, "no TICK(t+1) before every DONE(t)");
        status_is(32'h700, 32'h000, "no errors during run");

        // ---------- stale DONE is flagged ----------
        send_event(OP_DONE, 8'd1, 32'd7, 32'd2);
        status_is(32'h400, 32'h400, "stray DONE while idle flagged");
        axw(STATUS, 32'h700);

        // ---------- re-run without reloading weights ----------
        ticks_seen = 0;
        for (int k = 0; k < 64; k++) dones_sent_for[k] = 0;
        axw(CTRL, 32'h2);
        wait_status_bit(3, 20000, got);
        chk(got && ticks_seen == 4, "second run works without reloading (weights resident)");

        // ---------- step mode ----------
        ticks_seen = 0;
        for (int k = 0; k < 64; k++) dones_sent_for[k] = 0;
        axw(CTRL, 32'h100);                    // step_mode=1
        axw(CTRL, 32'h102);                    // start, keep step_mode
        for (int s = 0; s < 3; s++) begin
            wait_status_bit(4, 20000, got);
            chk(got && ticks_seen == s + 1, $sformatf("step mode: paused after timestep %0d", s));
            repeat (50) @(posedge clk);
            chk(ticks_seen == s + 1, "no TICK while paused");
            axw(CTRL, 32'h108);                // continue
        end
        wait_status_bit(3, 20000, got);
        chk(got && ticks_seen == 4, "step mode run finished");
        axw(CTRL, 32'h000);                    // step_mode off

        // ---------- timeout ----------
        auto_nodes = 0;
        axw(TMO, 32'd100);
        axw(CTRL, 32'h2);
        repeat (300) @(posedge clk);
        status_is(32'h204, 32'h200, "missing DONEs -> err_timeout, run stopped");
        axw(STATUS, 32'h700);
        axw(TMO, 32'd0);

        // ---------- abort ----------
        axw(CTRL, 32'h2);
        repeat (20) @(posedge clk);
        status_is(32'h4, 32'h4, "running again");
        axw(CTRL, 32'h4);
        status_is(32'h4, 32'h0, "abort stops the run");

        // ---------- re-arm for a new job clears 'loaded' ----------
        axw(JOB, 32'd9);
        axw(CTRL, 32'h1);
        axw(CTRL, 32'h2);
        status_is(32'h106, 32'h100, "new job: start refused until its weights are loaded");

        // ================= faults =================
        axw(STATUS, 32'h1F00);
        axw(JOB, 32'd7); axw(NODES, 32'd3); axw(STEPS, 32'd4); axw(TMO, 32'd0);

        // ---- bad load reported by node 2 ----
        axw(CTRL, 32'h1);
        send_event(OP_LOAD_ACK, 8'd0, 32'd7, 0);
        send_event(OP_LOAD_ACK, 8'd2, 32'd7, 0, 1'b1);
        status_is(32'h1003, 32'h1000, "node 2 reports a bad load: err_load_bad, NOT loaded");
        axr(8'h30, v);
        chk(v == 2, "FAIL_SRC names node 2");
        axw(CTRL, 32'h2);
        status_is(32'h104, 32'h100, "start refused after a bad load");
        axw(STATUS, 32'h1F00);

        // ---- reload properly, then node 1 fails timestep 2 ----
        axw(CTRL, 32'h1);
        send_event(OP_LOAD_ACK, 8'd0, 32'd7, 0); send_event(OP_LOAD_ACK, 8'd1, 32'd7, 0); send_event(OP_LOAD_ACK, 8'd2, 32'd7, 0);
        status_is(32'h2, 32'h2, "reloaded");
        ticks_seen = 0;
        for (int k = 0; k < 64; k++) dones_sent_for[k] = 0;
        fail_node = 1; fail_t = 2;
        auto_nodes = 3; auto_job = 32'd7;
        axw(CTRL, 32'h2);
        repeat (600) @(posedge clk);
        status_is(32'h80C, 32'h800, "node 1's failed timestep stops the run (err_node_fail)");
        axr(8'h30, v);
        chk(v == 1, "FAIL_SRC names node 1 (not overwritten by later healthy replies)");
        axr(CUR_T, v);
        chk(v == 2, "CUR_T shows the timestep that failed (2)");
        fail_node = -1;
        axw(STATUS, 32'h1F00);
        repeat (200) @(posedge clk);             // stray DONEs from the abandoned step
        axw(STATUS, 32'h1F00);
        ticks_seen = 0;
        for (int k = 0; k < 64; k++) dones_sent_for[k] = 0;
        axw(CTRL, 32'h2);
        wait_status_bit(3, 20000, got);
        chk(got && ticks_seen == 4, "rerun after the failure completes (weights still loaded)");

        // ---- lost-frame check ----
        ticks_seen = 0;
        for (int k = 0; k < 64; k++) dones_sent_for[k] = 0;
        spike_loss_t = 2;                        // one spike frame of timestep 1 never arrived
        axw(CTRL, 32'h2);
        repeat (600) @(posedge clk);
        status_is(32'h200C, 32'h2000, "spike frame lost in timestep 1 -> err_frame_loss at the end of timestep 2, run stopped");
        axr(CUR_T, v);
        chk(v == 2, "CUR_T shows the timestep whose check failed (2)");
        chk(ticks_seen == 3, "no TICK after the failed check");
        axr(8'h34, v);
        chk(v == {16'd8, 16'd9}, $sformatf("FRAME_CHECK: 9 frames expected, 8 received (0x%08h)", v));
        chk(irq, "error interrupt raised on a lost frame");
        spike_loss_t = -1;
        axw(STATUS, 32'h3F00);
        repeat (200) @(posedge clk);
        axw(STATUS, 32'h3F00);
        ticks_seen = 0;
        for (int k = 0; k < 64; k++) dones_sent_for[k] = 0;
        axw(CTRL, 32'h2);
        wait_status_bit(3, 20000, got);
        chk(got && ticks_seen == 4, "rerun after the lost frame completes");
        status_is(32'h3F00, 32'h0, "rerun: no error (timestep 0's leftover receptions are not checked)");
        axr(8'h34, v);
        chk(v == {16'd9, 16'd9}, "FRAME_CHECK of the clean run: 9 / 9");
        axr(8'h38, v);
        chk(v == {16'd4, 16'd4}, "OUT_FRAMES of the clean run: 4 sent, 4 delivered");

        ticks_seen = 0;
        for (int k = 0; k < 64; k++) dones_sent_for[k] = 0;
        out_loss_t = 1;                          // node 2's PKT_OUT of timestep 1 is lost
        axw(CTRL, 32'h2);
        repeat (600) @(posedge clk);
        status_is(32'h200C, 32'h2000, "PKT_OUT frame lost -> err_frame_loss, run stopped");
        axr(CUR_T, v);
        chk(v == 1, "CUR_T = 1: detected at the end of the same timestep");
        axr(8'h38, v);
        chk(v == {16'd1, 16'd2}, $sformatf("OUT_FRAMES: 2 sent, 1 delivered (0x%08h)", v));
        axw(STATUS, 32'h3F00);
        repeat (200) @(posedge clk);
        axw(STATUS, 32'h3F00);

        ticks_seen = 0;
        for (int k = 0; k < 64; k++) dones_sent_for[k] = 0;
        spike_loss_t = 2;
        axw(CTRL, 32'h200);                      // frame_check_off
        axr(CTRL, v);
        chk(v[9] && !v[8], "CTRL.frame_check_off reads back");
        axw(CTRL, 32'h202);
        wait_status_bit(3, 20000, got);
        chk(got && ticks_seen == 4, "frame_check_off: the same losses do not stop the run");
        status_is(32'h3F00, 32'h0, "frame_check_off: no error");
        spike_loss_t = -1; out_loss_t = -1;
        axw(CTRL, 32'h000);

        // ---- a node never acknowledges its load: watchdog in LOADING ----
        auto_nodes = 0;
        axw(TMO, 32'd100);
        axw(CTRL, 32'h1);
        send_event(OP_LOAD_ACK, 8'd0, 32'd7, 0);
        repeat (300) @(posedge clk);
        status_is(32'h203, 32'h200, "load never completes -> err_timeout, FSM back to idle");
        axw(STATUS, 32'h1F00);
        axw(TMO, 32'd0);

        // ---- illegal FSM encoding ----
        force dut.barrier_state[2:0] = 3'h7;
        repeat (1) @(posedge clk);
        release dut.barrier_state[2:0];
        repeat (3) @(posedge clk);
        chk(dut.barrier_state == 1, "illegal barrier state returned to idle (via BARRIER_RESET)");  // 1 = BARRIER_IDLE
        status_is(32'h400, 32'h400, "illegal state flagged err_unexpected");
        status_is(32'h3, 32'h0, "upset reset the barrier: not loading, not loaded");
        axr(JOB, v);
        chk(v == 0, "upset went through BARRIER_RESET: configuration registers cleared");
        axw(STATUS, 32'h1F00);
        axw(JOB, 32'd7); axw(NODES, 32'd3); axw(STEPS, 32'd4);   // software re-programs after the upset
        axw(CTRL, 32'h1);
        send_event(OP_LOAD_ACK, 8'd0, 32'd7, 0); send_event(OP_LOAD_ACK, 8'd1, 32'd7, 0); send_event(OP_LOAD_ACK, 8'd2, 32'd7, 0);
        ticks_seen = 0;
        for (int k = 0; k < 64; k++) dones_sent_for[k] = 0;
        auto_nodes = 3;
        axw(CTRL, 32'h2);
        wait_status_bit(3, 20000, got);
        chk(got && ticks_seen == 4, "full load + run works after the upset");

        if (fails == 0) $display("TEST PASSED: tb_snn_barrier_master");
        else            $display("TEST FAILED: tb_snn_barrier_master (%0d failures)", fails);
        $finish;
    end

    initial begin #5_000_000; $display("TEST FAILED: tb_snn_barrier_master timeout"); $finish; end
endmodule
