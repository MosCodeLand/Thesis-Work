// ---------------------------------------------------------------------------
// tb_snn_pmod_link_phy - "Aurora over Pmod": two boards, one 2x6 Pmod cable
//
//   board X: snn_pmod_pin_interface (role 0) + snn_pmod_link_phy user_clk 10.000 ns
//   board Y: snn_pmod_pin_interface (role 1) + snn_pmod_link_phy user_clk 10.013 ns (1300 ppm)
//   cable  : pin n <-> pin n, a different delay on every wire, pull-downs,
//            a contention monitor (both ends driving one wire), a plug
//            (cable_ok) and a bit-error injector on the data wires.
// Traffic in both directions, frames 1..32 beats with gaps; every 13th frame
// is sent already marked aborted (tkeep = ERR_TKEEP) and must stay marked.
// Checker rule: a frame delivered with tkeep = FF must be exactly a frame
// that was sent, in order. Anything damaged must arrive marked ERR_TKEEP.
//
// Phases
//   1. bring-up: role 0 drives first, role 1 follows, channel up both ends
//   2. clean traffic: every frame delivered exactly, throughput measured
//   3. bit errors on the wires: zero undetected errors, CRC catches them
//   4. cable pulled for 20 us: both ends drop (alive watchdog), re-lock on
//      re-plug, clean traffic again
//   5. link_reset on one end (what the bridge watchdog does): BOTH ends drop
//      channel_up (credit rebuild needs that), come back, clean traffic
//   6. illegal FSM states in link/TX/decoder/lock/guard FSMs -> recovery
//   7. drive guard: two role-1 ends never drive; two role-0 ends -> the
//      later one reports a conflict and stays off; flipping its role fixes it
// ---------------------------------------------------------------------------
`timescale 1ns/1ps

// ---------------- frame generator (one per direction): pmod_frame_generator ----------------
module pmod_frame_generator #(parameter int SEED = 1, parameter int MAXB = 32, parameter logic [7:0] ERR = 8'hF0) (
    input  logic        i_clk,
    input  logic        i_chan,
    input  logic        i_rdy,
    output logic [63:0] o_d,
    output logic [7:0]  o_k,
    output logic        o_l,
    output logic        o_v
);
    function automatic logic [63:0] gen(input int id, input int i);
        return {16'(id), 8'(i), (40'(id) * 40'd2654435761) ^ (40'(i) * 40'd40503) ^ 40'h5A5A5A5A5A};
    endfunction

    int     id = 0, beat = 0, limit = 0, gap_pct = 10, sent = 0, abandoned = 0, beats = 0;
    bit     cmpl [8192];
    int     lens [8192];
    integer seed = SEED;

    initial begin o_v = 0; o_d = 0; o_k = 8'hFF; o_l = 0; end

    always @(posedge i_clk) begin
        if (o_v && i_rdy) begin
            beats++;
            if (beat == lens[id] - 1) begin cmpl[id] = 1; sent++; id++; beat = 0; end
            else beat++;
        end
        if (!i_chan && beat != 0) begin abandoned++; id++; beat = 0; end   // a bridge flushes the rest
        if (lens[id] == 0) lens[id] = 1 + ({$random(seed)} % MAXB);
        if (o_v && !i_rdy && i_chan) begin
            // hold (AXI-Stream rule)
        end else if (i_chan && id < limit && ({$random(seed)} % 100) >= gap_pct) begin
            o_v <= 1'b1;
            o_d <= gen(id, beat);
            o_l <= (beat == lens[id] - 1);
            o_k <= (beat == lens[id] - 1 && id % 13 == 0) ? ERR : 8'hFF;
        end else begin
            o_v <= 1'b0;
        end
    end
endmodule

module tb_snn_pmod_link_phy;
    localparam logic [7:0] ERR = 8'hF0;

    logic rst = 1;
    logic cx = 0, cy = 0;
    always #5.0   cx = ~cx;
    always #5.0065 cy = ~cy;

    // ---------------- board X ----------------
    logic [7:0]  x_i, x_o, x_oe;
    logic [2:0]  x_ptx, x_prx;
    logic        x_prxc, x_drv, x_conf, x_up, x_rdy, x_rv, x_rl, x_lrst = 0, x_role = 0, x_wd;
    logic [63:0] x_rd;
    logic [7:0]  x_rk;
    logic [15:0] x_crc, x_blk, x_rt;
    logic        x_lk;
    logic [1:0]  x_rem;
    logic [63:0] gx_d; logic [7:0] gx_k; logic gx_l, gx_v;

    snn_pmod_pin_interface u_pins_x (.i_rst(rst), .i_user_clk(cx), .i_role(x_role), .i_phy_tx_data(x_ptx), .o_phy_rx_clk(x_prxc),
                      .o_phy_rx_data(x_prx), .i_pin_in(x_i), .o_pin_out(x_o), .o_pin_output_enable(x_oe), .o_driving(x_drv), .o_role_conflict(x_conf));
    snn_pmod_link_phy #(.ALIVE_TIMEOUT_CYCLES(1024), .TRAINING_TIMEOUT_CYCLES(60000)) u_phy_x (
        .i_rst(rst), .i_user_clk(cx), .i_link_reset(x_lrst), .o_channel_up(x_up),
        .i_tx_tdata(gx_d), .i_tx_tkeep(gx_k), .i_tx_tlast(gx_l), .i_tx_tvalid(gx_v), .o_tx_tready(x_rdy),
        .o_rx_tdata(x_rd), .o_rx_tkeep(x_rk), .o_rx_tlast(x_rl), .o_rx_tvalid(x_rv),
        .o_pin_tx_data(x_ptx), .i_pin_rx_clk(x_prxc), .i_pin_rx_data(x_prx),
        .o_status_rx_locked(x_lk), .o_status_peer_link(x_rem), .o_crc_error_count(x_crc), .o_block_error_count(x_blk),
        .o_retrain_count(x_rt), .o_watchdog_expired_pulse(x_wd));
    pmod_frame_generator #(.SEED(11)) gen_x (.i_clk(cx), .i_chan(x_up), .i_rdy(x_rdy), .o_d(gx_d), .o_k(gx_k), .o_l(gx_l), .o_v(gx_v));

    // ---------------- board Y ----------------
    logic [7:0]  y_i, y_o, y_oe;
    logic [2:0]  y_ptx, y_prx;
    logic        y_prxc, y_drv, y_conf, y_up, y_rdy, y_rv, y_rl, y_lrst = 0, y_role = 1, y_wd;
    logic [63:0] y_rd;
    logic [7:0]  y_rk;
    logic [15:0] y_crc, y_blk, y_rt;
    logic        y_lk;
    logic [1:0]  y_rem;
    logic [63:0] gy_d; logic [7:0] gy_k; logic gy_l, gy_v;

    snn_pmod_pin_interface u_pins_y (.i_rst(rst), .i_user_clk(cy), .i_role(y_role), .i_phy_tx_data(y_ptx), .o_phy_rx_clk(y_prxc),
                      .o_phy_rx_data(y_prx), .i_pin_in(y_i), .o_pin_out(y_o), .o_pin_output_enable(y_oe), .o_driving(y_drv), .o_role_conflict(y_conf));
    snn_pmod_link_phy #(.ALIVE_TIMEOUT_CYCLES(1024), .TRAINING_TIMEOUT_CYCLES(60000)) u_phy_y (
        .i_rst(rst), .i_user_clk(cy), .i_link_reset(y_lrst), .o_channel_up(y_up),
        .i_tx_tdata(gy_d), .i_tx_tkeep(gy_k), .i_tx_tlast(gy_l), .i_tx_tvalid(gy_v), .o_tx_tready(y_rdy),
        .o_rx_tdata(y_rd), .o_rx_tkeep(y_rk), .o_rx_tlast(y_rl), .o_rx_tvalid(y_rv),
        .o_pin_tx_data(y_ptx), .i_pin_rx_clk(y_prxc), .i_pin_rx_data(y_prx),
        .o_status_rx_locked(y_lk), .o_status_peer_link(y_rem), .o_crc_error_count(y_crc), .o_block_error_count(y_blk),
        .o_retrain_count(y_rt), .o_watchdog_expired_pulse(y_wd));
    pmod_frame_generator #(.SEED(22)) gen_y (.i_clk(cy), .i_chan(y_up), .i_rdy(y_rdy), .o_d(gy_d), .o_k(gy_k), .o_l(gy_l), .o_v(gy_v));

    // ---------------- cable: pin n <-> pin n ----------------
    logic       cable_ok = 1;
    logic [7:0] flip = 8'h00;         // bit-error injector (data wires only)
    logic [7:0] x2y, y2x;             // what each end drives onto the wire, after the cable
    genvar gp;
    generate
        for (gp = 0; gp < 8; gp++) begin : w
            // wire delays 0.4 .. 1.8 ns, different per wire (skew)
            assign #(0.4 + 0.2 * gp) x2y[gp] = (x_oe[gp] & cable_ok) ? (x_o[gp] ^ flip[gp]) : 1'b0;
            assign #(0.4 + 0.2 * gp) y2x[gp] = (y_oe[gp] & cable_ok) ? (y_o[gp] ^ flip[gp]) : 1'b0;
            assign x_i[gp] = x_oe[gp] ? x_o[gp] : y2x[gp];      // pull-down when nobody drives
            assign y_i[gp] = y_oe[gp] ? y_o[gp] : x2y[gp];
        end
    endgenerate

    int contention = 0;
    always @(posedge cx) if (cable_ok && |(x_oe & y_oe)) contention++;

    // ---------------- checkers ----------------
    function automatic logic [63:0] gen(input int id, input int i);
        return {16'(id), 8'(i), (40'(id) * 40'd2654435761) ^ (40'(i) * 40'd40503) ^ 40'h5A5A5A5A5A};
    endfunction

    `define CHECKER(P, NM, CLK, UP, RV, RD, RK, RL, GEN) \
        logic [63:0] P``_buf [64]; \
        int P``_n = 0, P``_good = 0, P``_sab = 0, P``_ab = 0, P``_bad = 0, P``_last = -1, P``_beats = 0; \
        always @(posedge CLK) begin \
            if (!UP) P``_n = 0; \
            else if (RV) begin \
                P``_beats++; \
                if (P``_n < 64) P``_buf[P``_n] = RD; \
                P``_n++; \
                if (RL) begin \
                    int id; bit ok; \
                    id = P``_buf[0][63:48]; \
                    ok = (P``_n <= 64) && (P``_n == GEN.lens[id]) && GEN.cmpl[id]; \
                    for (int i = 0; i < P``_n && i < 64; i++) if (P``_buf[i] != gen(id, i)) ok = 0; \
                    if (RK == 8'hFF) begin \
                        if (!ok || id % 13 == 0 || id <= P``_last) begin \
                            P``_bad++; \
                            if (P``_bad < 5) $display("%t %s: BAD frame accepted as good (id %0d, %0d beats, last good %0d)", \
                                                       $time, NM, id, P``_n, P``_last); \
                        end else begin P``_good++; P``_last = id; end \
                    end else if (RK == ERR) begin \
                        if (ok && id % 13 == 0 && id > P``_last) begin P``_sab++; P``_last = id; end \
                        else P``_ab++; \
                    end else begin \
                        P``_bad++; $display("%t %s: frame with corrupt tkeep %h", $time, NM, RK); \
                    end \
                    P``_n = 0; \
                end \
            end \
        end

    `CHECKER(cy, "X->Y", cy, y_up, y_rv, y_rd, y_rk, y_rl, gen_x)    // X -> Y
    `CHECKER(cxx, "Y->X", cx, x_up, x_rv, x_rd, x_rk, x_rl, gen_y)   // Y -> X

    int fails = 0;
    task automatic chk(input bit c, input string m);
        if (!c) begin fails++; $display("%t FAIL %s", $time, m); end
        else $display("ok   %s", m);
    endtask

    // count channel_up falls on each end
    int x_drops = 0, y_drops = 0, x_wds = 0, y_wds = 0;
    logic x_up_q = 0, y_up_q = 0;
    always @(posedge cx) begin if (x_up_q && !x_up) x_drops++; x_up_q <= x_up; if (x_wd) x_wds++; end
    always @(posedge cy) begin if (y_up_q && !y_up) y_drops++; y_up_q <= y_up; if (y_wd) y_wds++; end

    // run N more frames each way and wait for them
    task traffic(input int nfr, input int max_us);
        int tx0, ty0;
        tx0 = gen_x.limit; ty0 = gen_y.limit;
        gen_x.limit = gen_x.id + nfr; gen_y.limit = gen_y.id + nfr;
        fork
            begin wait (gen_x.id >= gen_x.limit && gen_y.id >= gen_y.limit); end
            begin #(max_us * 1000.0); end
        join_any
        disable fork;
        #3000;
    endtask

    // clean-phase check: every frame sent since the marks arrived exactly
    int mg_y, ms_y, ma_y, mg_x, ms_x, ma_x, sent_x0, sent_y0;
    task automatic mark();
        mg_y = cy_good; ms_y = cy_sab; ma_y = cy_ab; mg_x = cxx_good; ms_x = cxx_sab; ma_x = cxx_ab;
        sent_x0 = gen_x.sent; sent_y0 = gen_y.sent;
    endtask
    task automatic clean_check(input string m);
        int dy, dx;
        dy = (cy_good - mg_y) + (cy_sab - ms_y);
        dx = (cxx_good - mg_x) + (cxx_sab - ms_x);
        chk(dy == gen_x.sent - sent_x0 && cy_ab == ma_y && dx == gen_y.sent - sent_y0 && cxx_ab == ma_x &&
            cy_bad == 0 && cxx_bad == 0,
            $sformatf("%s: X->Y %0d/%0d, Y->X %0d/%0d frames exact, none aborted", m,
                      dy, gen_x.sent - sent_x0, dx, gen_y.sent - sent_y0));
    endtask

    // ---------------- drive-guard test pair (phase 7) ----------------
    logic       grst_p = 1, grst_q = 1, role_p = 1, role_q = 1;
    logic [7:0] p_i, p_o, p_oe, q_i, q_o, q_oe;
    logic [2:0] p_tx, q_tx;
    logic       p_drv, p_conf, q_drv, q_conf;
    integer     gseed = 5;
    always @(posedge cx) begin p_tx <= $random(gseed); q_tx <= $random(gseed); end   // scrambled-looking data
    snn_pmod_pin_interface u_guard_pins_p (.i_rst(grst_p), .i_user_clk(cx), .i_role(role_p), .i_phy_tx_data(p_tx), .o_phy_rx_clk(), .o_phy_rx_data(),
                      .i_pin_in(p_i), .o_pin_out(p_o), .o_pin_output_enable(p_oe), .o_driving(p_drv), .o_role_conflict(p_conf));
    snn_pmod_pin_interface u_guard_pins_q (.i_rst(grst_q), .i_user_clk(cy), .i_role(role_q), .i_phy_tx_data(q_tx), .o_phy_rx_clk(), .o_phy_rx_data(),
                      .i_pin_in(q_i), .o_pin_out(q_o), .o_pin_output_enable(q_oe), .o_driving(q_drv), .o_role_conflict(q_conf));
    assign p_i = p_oe | q_oe ? ((p_oe & p_o) | (q_oe & q_o)) : 8'h00;
    assign q_i = p_i;
    int g_contention = 0;
    always @(posedge cx) if (|(p_oe & q_oe)) g_contention++;

    real t0, t1;
    int  b0, b1, b2;
    initial begin
        #200 rst = 0;

        // ===== 1. bring-up =====
        fork
            begin wait (x_up && y_up); end
            begin #200_000; end
        join_any
        disable fork;
        chk(x_up && y_up, "channel up on both boards");
        chk(x_drv && y_drv && !x_conf && !y_conf, "role 0 drives the top row, role 1 the bottom row");
        chk(contention == 0, "no wire was ever driven from both ends");

        // ===== 2. clean traffic + throughput =====
        mark();
        t0 = $realtime; b0 = gen_x.beats;
        gen_x.gap_pct = 0; gen_y.gap_pct = 0;
        traffic(150, 2000);
        t1 = $realtime;
        clean_check("clean traffic");
        $display("     X->Y payload rate: %0.1f%% of the raw 64-bit block rate (1 block / 22 clocks)",
                 100.0 * (gen_x.beats - b0) / ((t1 - t0 - 3000) / 10.0 / 22.0));
        gen_x.gap_pct = 30; gen_y.gap_pct = 30;
        mark();
        traffic(150, 3000);
        clean_check("traffic with gaps inside frames (FILL blocks)");

        // ===== 3. bit errors =====
        mark();
        fork
            begin
                integer es; es = 3;
                #1;
                while (gen_x.id < gen_x.limit || gen_y.id < gen_y.limit || gen_x.limit == 0) begin
                    #(1500 + {$random(es)} % 3000);
                    flip = 8'h1 << (1 + ({$random(es)} % 3) + 4 * ({$random(es)} % 2));   // a data wire
                    #10 flip = 8'h00;
                end
            end
            traffic(300, 8000);
        join
        flip = 8'h00;
        #20000;
        chk(cy_bad == 0 && cxx_bad == 0, "bit errors: no corrupted frame was delivered as good");
        chk(x_crc + y_crc + x_blk + y_blk > 0,
            $sformatf("bit errors detected (crc %0d/%0d, block %0d/%0d), frames marked aborted %0d/%0d",
                      x_crc, y_crc, x_blk, y_blk, cxx_ab - ma_x, cy_ab - ma_y));
        wait (x_up && y_up);
        mark();
        traffic(60, 2000);
        clean_check("after bit errors");

        // ===== 4. cable pulled =====
        b0 = x_drops + y_drops;
        b1 = x_wds + y_wds;
        b2 = x_rt + y_rt;
        cable_ok = 0;
        #20000;
        chk(!x_up && !y_up && x_drops + y_drops - b0 == 2 && x_wds > 0 && y_wds > 0,
            "cable pulled: both ends dropped channel_up (alive watchdog)");
        // received clocks are stopped: the RX domains cannot be reset, so both ends wait in
        // LINK_RETRAIN for the reset acknowledge, never trust the frozen lock flag, and stay quiet
        chk(u_phy_x.link_state == u_phy_x.LINK_RETRAIN && u_phy_y.link_state == u_phy_y.LINK_RETRAIN &&
            !x_lk && !y_lk && x_wds + y_wds - b1 == 2 && x_rt + y_rt - b2 == 2,
            $sformatf("cable pulled: both ends wait in LINK_RETRAIN, lock not trusted, one watchdog event / retrain each (%0d/%0d)",
                      x_wds + y_wds - b1, x_rt + y_rt - b2));
        cable_ok = 1;
        fork begin wait (x_up && y_up); end begin #200_000; end join_any
        disable fork;
        chk(x_up && y_up, "re-plugged: link re-locked by itself");
        mark();
        traffic(60, 2000);
        clean_check("after re-plug");

        // ===== 5. link reset from one end =====
        b0 = y_drops;
        @(posedge cx); x_lrst = 1;
        #1000 x_lrst = 0;
        #2000;
        chk(y_drops - b0 == 1, "link_reset on X also dropped Y's channel (both bridges rebuild credits)");
        fork begin wait (x_up && y_up); end begin #200_000; end join_any
        disable fork;
        chk(x_up && y_up, "link back up after the reset");
        mark();
        traffic(60, 2000);
        clean_check("after link reset");

        // ===== 6. illegal FSM states =====
        @(negedge cx);
        // 3-bit FSMs (RESET state added): 7 is illegal; lock FSM is 2 bits: 3 is illegal
        force u_phy_x.link_state[2:0] = 3'd7; force u_phy_x.tx_state[2:0] = 3'd7; force u_phy_x.decoder_state[2:0] = 3'd7; force u_pins_x.guard_state[2:0] = 3'd7;
        @(negedge cx);
        release u_phy_x.link_state[2:0]; release u_phy_x.tx_state[2:0]; release u_phy_x.decoder_state[2:0]; release u_pins_x.guard_state[2:0];
        @(negedge y_prxc);
        force u_phy_y.lock_state[1:0] = 2'd3;
        @(negedge y_prxc);
        release u_phy_y.lock_state[1:0];
        #100;
        chk(u_phy_x.link_state != 3'd7 && u_phy_x.tx_state != 3'd7 && u_phy_x.decoder_state != 3'd7 && u_pins_x.guard_state != 3'd7 && u_phy_y.lock_state != 2'd3,
            "illegal link/TX/decoder/guard/lock states left immediately");
        fork begin wait (x_up && y_up); end begin #300_000; end join_any
        disable fork;
        #5000;
        wait (x_up && y_up);
        mark();
        traffic(60, 2000);
        clean_check("after illegal-state upsets");
        chk(contention == 0, "no wire was ever driven from both ends (whole test)");

        // ===== 7. drive guard =====
        role_p = 1; role_q = 1;
        grst_p = 0; grst_q = 0;
        #40000;
        chk(!p_drv && !q_drv, "two role-1 ends (wrong cable): neither drives");
        grst_p = 1; grst_q = 1; role_p = 0; role_q = 0;
        #200 grst_p = 0;                      // P powers up first
        #20000 grst_q = 0;                    // Q (also role 0) later
        #40000;
        chk(p_drv && !q_drv && q_conf, "two role-0 ends: the later one sees the wire driven and stays off");
        role_q = 1;                            // fix it with the switch
        #40000;
        chk(p_drv && q_drv && !q_conf, "role switch flipped: both drive their own rows");
        chk(g_contention == 0, "guard test: no wire driven from both ends");

        $display("     retrains X/Y %0d/%0d, crc errors %0d/%0d, block errors %0d/%0d",
                 x_rt, y_rt, x_crc, y_crc, x_blk, y_blk);
        if (fails == 0) $display("TEST PASSED: tb_snn_pmod_link_phy");
        else            $display("TEST FAILED: tb_snn_pmod_link_phy (%0d failures)", fails);
        $finish;
    end

    initial begin #40_000_000; $display("TEST FAILED: tb_snn_pmod_link_phy timeout"); $finish; end
endmodule
