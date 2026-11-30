// ---------------------------------------------------------------------------
// tb_snn_link_bridge
// Two snn_link_bridge instances (FPGA A and FPGA B) connected through a
// behavioural Aurora channel model (aurora_channel_model) in both directions, three unrelated clocks (sys_a, sys_b, user_clk).
// The testbench plays the PHY: when a bridge raises sys_link_reset_request the
// channel goes down for a while and comes back, like a PHY re-init.
//
// Phases
//   1. throughput   : free-running traffic both ways, measure goodput
//   2. error marking: a frame flagged aborted (tuser) on A arrives flagged on B
//   3. oversize     : one frame > MAX_FRAME_BEATS is counted, delivered intact
//   4. backpressure : receivers accept 25% of cycles, RX overflow must stay 0
//   5. link drops   : channel_up drops twice mid-traffic; framing recovers
//   6. credit loss  : A's credits are wiped (lost-credit deadlock). TX watchdog
//                     must request a link reset; traffic must recover
//   7. RX stuck     : B's RX FSM is forced into "mid-frame" with nothing
//                     arriving. RX watchdog closes the frame and resets the link
//   8. illegal state: both TX and RX FSMs are forced to illegal encodings;
//                     they must return to a legal state and carry traffic
//   9. drain        : stop traffic, every frame sent must have arrived
// ---------------------------------------------------------------------------
`timescale 1ns/1ps

// ---------------- traffic generator (sys domain) ----------------
module tb_link_traffic_generator import snn_pkg::*; #(
    parameter logic [7:0] SRC  = 8'd0,
    parameter logic [7:0] DST  = 8'd1,
    parameter int         MAXP = 63,
    parameter int         SEED = 1
)(
    input  logic        i_clk,
    input  logic        i_rst,
    input  logic        i_en,
    input  logic        i_big_req,          // send one oversize frame
    input  logic        i_err_req,          // send one frame flagged aborted
    output logic [63:0] o_tdata,
    output logic        o_tlast,
    output logic        o_tuser,
    output logic        o_tvalid,
    input  logic        i_tready,
    output logic [31:0] o_seq,
    output logic        o_mid,
    output int          o_frames_done
);
    integer      seed;
    logic [8:0]  beat;
    logic [7:0]  len;
    logic        big_sent, err_sent, cur_err;
    logic [31:0] s;
    logic [8:0]  b;
    logic [7:0]  L;
    logic [3:0]  T;

    initial seed = SEED;
    assign o_mid = (beat != 0);

    always @(posedge i_clk) begin
        if (i_rst) begin
            o_tvalid <= 1'b0; o_tlast <= 1'b0; o_tuser <= 1'b0; o_tdata <= '0;
            o_seq <= '0; beat <= '0; len <= '0; o_frames_done <= 0;
            big_sent <= 1'b0; err_sent <= 1'b0; cur_err <= 1'b0;
        end else begin
            s = o_seq; b = beat;
            if (o_tvalid && i_tready) begin
                if (o_tlast) begin s = s + 1; b = 0; o_frames_done <= o_frames_done + 1; end
                else b = b + 1;
            end
            o_seq <= s; beat <= b;
            if (!o_tvalid || i_tready) begin
                if ((i_en || b != 0) && ({$random(seed)} % 8) != 0) begin
                    o_tvalid <= 1'b1;
                    if (b == 0) begin
                        cur_err <= 1'b0;
                        if (i_big_req && !big_sent)      begin L = 8'd69; big_sent <= 1'b1; end
                        else if (i_err_req && !err_sent) begin L = 8'd3;  err_sent <= 1'b1; cur_err <= 1'b1; end
                        else L = 8'({$random(seed)} % (MAXP + 1));
                        len   <= L;
                        T     = 4'd1 + 4'(s % 5);
                        o_tdata <= mk_hdr(T, DST, SRC, L, s);
                        o_tlast <= (L == 0);
                        o_tuser <= 1'b0;
                    end else begin
                        o_tdata <= {s ^ 32'hA5A5_0000, 23'd0, b};
                        o_tlast <= (b == {1'b0, len});
                        o_tuser <= cur_err && (b == {1'b0, len});
                    end
                end else begin
                    o_tvalid <= 1'b0;
                end
            end
        end
    end
endmodule

// ---------------- frame checker (sys domain) ----------------
module tb_link_frame_checker import snn_pkg::*; #(
    parameter int SEED = 3
)(
    input  logic        i_clk,
    input  logic        i_rst,
    input  logic [4:0]  i_rdy,              // P(tready) = rdy/16
    input  logic        i_allow_gap,        // sequence gaps allowed (link drops)
    input  logic [63:0] i_tdata,
    input  logic        i_tlast,
    input  logic        i_tuser,
    input  logic        i_tvalid,
    output logic        o_tready,
    output int          o_frames_ok,
    output int          o_errors,
    output int          o_aborted,          // frames ending with tuser=1
    output int          o_stray_term,       // terminators outside any frame
    output int          o_beats,
    output logic [31:0] o_last_seq,
    output logic        o_in_frame
);
    integer      seed;
    logic        have_last;
    logic [31:0] cseq;
    logic [7:0]  clen;
    logic [8:0]  b;
    logic [3:0]  T;
    snn_hdr_t    h;

    initial seed = SEED;

    task automatic fail(input string msg);
        o_errors = o_errors + 1;
        if (o_errors <= 10) $display("%t %m ERROR: %s", $time, msg);
    endtask

    always @(posedge i_clk) begin
        if (i_rst) begin
            o_tready <= 1'b0; o_frames_ok <= 0; o_errors = 0; o_aborted <= 0; o_stray_term <= 0; o_beats <= 0;
            o_last_seq <= '0; have_last <= 1'b0; o_in_frame <= 1'b0; cseq <= '0; clen <= '0; b <= '0;
        end else begin
            o_tready <= ({$random(seed)} % 16) < i_rdy;
            if (i_tvalid && o_tready) begin
                o_beats <= o_beats + 1;
                h = i_tdata;
                if (!o_in_frame) begin
                    if (i_tuser) begin
                        o_stray_term <= o_stray_term + 1;
                    end else begin
                        T = 4'd1 + 4'(h.arg % 5);
                        if (h.ptype != T || h.flags != 0) fail("bad header type/flags");
                        if (have_last) begin
                            if (i_allow_gap ? (h.arg <= o_last_seq) : (h.arg != o_last_seq + 1))
                                fail($sformatf("sequence %0d after %0d", h.arg, o_last_seq));
                        end else if (!i_allow_gap && h.arg != 0) fail("first frame is not seq 0");
                        if (i_tlast != (h.len == 0)) fail("tlast / len mismatch on header");
                        cseq <= h.arg; clen <= h.len; b <= 9'd1;
                        if (i_tlast) begin
                            o_frames_ok <= o_frames_ok + 1; o_last_seq <= h.arg; have_last <= 1'b1;
                        end else o_in_frame <= 1'b1;
                    end
                end else begin
                    if (i_tuser) begin
                        if (!i_tlast) fail("tuser without tlast");
                        o_aborted <= o_aborted + 1; o_in_frame <= 1'b0; o_last_seq <= cseq; have_last <= 1'b1;
                    end else begin
                        if (i_tdata != {cseq ^ 32'hA5A5_0000, 23'd0, b}) fail("payload corrupted");
                        if (i_tlast != (b == {1'b0, clen})) fail("tlast / len mismatch on payload");
                        b <= b + 1'b1;
                        if (i_tlast) begin
                            o_frames_ok <= o_frames_ok + 1; o_last_seq <= cseq; have_last <= 1'b1; o_in_frame <= 1'b0;
                        end
                    end
                end
            end
        end
    end
endmodule

// ---------------- top ----------------
module tb_snn_link_bridge;
    localparam int WATCHDOG_CYCLES = 2000; // link watchdog (user_clk cycles) for this test

    logic arst = 1'b1;
    logic sys_a = 0, sys_b = 0, uclk = 0;
    always #2.0 sys_a = ~sys_a;     // 250 MHz
    always #2.6 sys_b = ~sys_b;     // ~192 MHz
    always #3.1 uclk  = ~uclk;      // ~161 MHz

    // channel_up = cable state AND not in a PHY re-init
    logic       cable = 1'b0;
    logic       phy_reinit = 1'b0;
    logic       chan_up;
    assign chan_up = cable & ~phy_reinit;

    logic       en = 1'b0, big_req = 1'b0, err_req = 1'b0, allow_gap = 1'b0;
    logic [4:0] rdy = 5'd16;

    // A side
    logic [63:0] ga_tdata, ra_tdata, a_tx_tdata, a_rx_tdata;
    logic [7:0]  a_tx_tkeep, a_rx_tkeep;
    logic        ga_tlast, ga_tuser, ga_tvalid, ga_tready, ra_tlast, ra_tuser, ra_tvalid, ra_tready;
    logic        a_tx_tlast, a_tx_tvalid, a_tx_tready, a_rx_tlast, a_rx_tvalid, a_link, a_rreq, a_wdev;
    logic [15:0] a_trunc, a_ovf, a_flush, a_over, a_wd;
    // B side
    logic [63:0] gb_tdata, rb_tdata, b_tx_tdata, b_rx_tdata;
    logic [7:0]  b_tx_tkeep, b_rx_tkeep;
    logic        gb_tlast, gb_tuser, gb_tvalid, gb_tready, rb_tlast, rb_tuser, rb_tvalid, rb_tready;
    logic        b_tx_tlast, b_tx_tvalid, b_tx_tready, b_rx_tlast, b_rx_tvalid, b_link, b_rreq, b_wdev;
    logic [15:0] b_trunc, b_ovf, b_flush, b_over, b_wd;

    logic [31:0] ga_seq, gb_seq, ca_last, cb_last;
    logic        ga_mid, gb_mid, ca_in, cb_in;
    int          ga_frames, gb_frames;
    int          ca_ok, ca_err, ca_ab, ca_st, ca_beats, cb_ok, cb_err, cb_ab, cb_st, cb_beats;

    tb_link_traffic_generator #(.SRC(8'd0), .DST(8'd1), .SEED(101)) gen_a (
        .i_clk(sys_a), .i_rst(arst), .i_en(en), .i_big_req(big_req), .i_err_req(err_req),
        .o_tdata(ga_tdata), .o_tlast(ga_tlast), .o_tuser(ga_tuser), .o_tvalid(ga_tvalid), .i_tready(ga_tready),
        .o_seq(ga_seq), .o_mid(ga_mid), .o_frames_done(ga_frames));
    tb_link_traffic_generator #(.SRC(8'd1), .DST(8'd0), .SEED(202)) gen_b (
        .i_clk(sys_b), .i_rst(arst), .i_en(en), .i_big_req(1'b0), .i_err_req(1'b0),
        .o_tdata(gb_tdata), .o_tlast(gb_tlast), .o_tuser(gb_tuser), .o_tvalid(gb_tvalid), .i_tready(gb_tready),
        .o_seq(gb_seq), .o_mid(gb_mid), .o_frames_done(gb_frames));

    snn_link_bridge #(.WATCHDOG_CYCLES(WATCHDOG_CYCLES), .LINK_RESET_HOLD_CYCLES(64)) dut_a (
        .i_rst(arst), .i_sys_clk(sys_a),
        .i_s_axis_tdata(ga_tdata), .i_s_axis_tlast(ga_tlast), .i_s_axis_tuser(ga_tuser),
        .i_s_axis_tvalid(ga_tvalid), .o_s_axis_tready(ga_tready),
        .o_m_axis_tdata(ra_tdata), .o_m_axis_tlast(ra_tlast), .o_m_axis_tuser(ra_tuser),
        .o_m_axis_tvalid(ra_tvalid), .i_m_axis_tready(ra_tready),
        .o_sys_link_up(a_link), .o_sys_link_reset_request(a_rreq), .o_sys_watchdog_pulse(a_wdev),
        .o_sys_rx_truncated_count(a_trunc), .o_sys_rx_overflow_count(a_ovf),
        .o_sys_tx_flush_count(a_flush), .o_sys_oversize_count(a_over), .o_sys_watchdog_count(a_wd),
        .i_user_clk(uclk), .i_phy_channel_up(chan_up),
        .o_phy_tx_tdata(a_tx_tdata), .o_phy_tx_tkeep(a_tx_tkeep), .o_phy_tx_tlast(a_tx_tlast),
        .o_phy_tx_tvalid(a_tx_tvalid), .i_phy_tx_tready(a_tx_tready),
        .i_phy_rx_tdata(a_rx_tdata), .i_phy_rx_tkeep(a_rx_tkeep), .i_phy_rx_tlast(a_rx_tlast), .i_phy_rx_tvalid(a_rx_tvalid));

    snn_link_bridge #(.WATCHDOG_CYCLES(WATCHDOG_CYCLES), .LINK_RESET_HOLD_CYCLES(64)) dut_b (
        .i_rst(arst), .i_sys_clk(sys_b),
        .i_s_axis_tdata(gb_tdata), .i_s_axis_tlast(gb_tlast), .i_s_axis_tuser(gb_tuser),
        .i_s_axis_tvalid(gb_tvalid), .o_s_axis_tready(gb_tready),
        .o_m_axis_tdata(rb_tdata), .o_m_axis_tlast(rb_tlast), .o_m_axis_tuser(rb_tuser),
        .o_m_axis_tvalid(rb_tvalid), .i_m_axis_tready(rb_tready),
        .o_sys_link_up(b_link), .o_sys_link_reset_request(b_rreq), .o_sys_watchdog_pulse(b_wdev),
        .o_sys_rx_truncated_count(b_trunc), .o_sys_rx_overflow_count(b_ovf),
        .o_sys_tx_flush_count(b_flush), .o_sys_oversize_count(b_over), .o_sys_watchdog_count(b_wd),
        .i_user_clk(uclk), .i_phy_channel_up(chan_up),
        .o_phy_tx_tdata(b_tx_tdata), .o_phy_tx_tkeep(b_tx_tkeep), .o_phy_tx_tlast(b_tx_tlast),
        .o_phy_tx_tvalid(b_tx_tvalid), .i_phy_tx_tready(b_tx_tready),
        .i_phy_rx_tdata(b_rx_tdata), .i_phy_rx_tkeep(b_rx_tkeep), .i_phy_rx_tlast(b_rx_tlast), .i_phy_rx_tvalid(b_rx_tvalid));

    aurora_channel_model #(.LATENCY_CYCLES(24), .RANDOM_SEED(5)) channel_ab (
        .i_user_clk(uclk), .i_channel_up(chan_up),
        .i_tx_tdata(a_tx_tdata), .i_tx_tkeep(a_tx_tkeep), .i_tx_tlast(a_tx_tlast), .i_tx_tvalid(a_tx_tvalid), .o_tx_tready(a_tx_tready),
        .o_rx_tdata(b_rx_tdata), .o_rx_tkeep(b_rx_tkeep), .o_rx_tlast(b_rx_tlast), .o_rx_tvalid(b_rx_tvalid));
    aurora_channel_model #(.LATENCY_CYCLES(24), .RANDOM_SEED(9)) channel_ba (
        .i_user_clk(uclk), .i_channel_up(chan_up),
        .i_tx_tdata(b_tx_tdata), .i_tx_tkeep(b_tx_tkeep), .i_tx_tlast(b_tx_tlast), .i_tx_tvalid(b_tx_tvalid), .o_tx_tready(b_tx_tready),
        .o_rx_tdata(a_rx_tdata), .o_rx_tkeep(a_rx_tkeep), .o_rx_tlast(a_rx_tlast), .o_rx_tvalid(a_rx_tvalid));

    tb_link_frame_checker #(.SEED(303)) chk_b (
        .i_clk(sys_b), .i_rst(arst), .i_rdy(rdy), .i_allow_gap(allow_gap),
        .i_tdata(rb_tdata), .i_tlast(rb_tlast), .i_tuser(rb_tuser), .i_tvalid(rb_tvalid), .o_tready(rb_tready),
        .o_frames_ok(cb_ok), .o_errors(cb_err), .o_aborted(cb_ab), .o_stray_term(cb_st), .o_beats(cb_beats),
        .o_last_seq(cb_last), .o_in_frame(cb_in));
    tb_link_frame_checker #(.SEED(404)) chk_a (
        .i_clk(sys_a), .i_rst(arst), .i_rdy(rdy), .i_allow_gap(allow_gap),
        .i_tdata(ra_tdata), .i_tlast(ra_tlast), .i_tuser(ra_tuser), .i_tvalid(ra_tvalid), .o_tready(ra_tready),
        .o_frames_ok(ca_ok), .o_errors(ca_err), .o_aborted(ca_ab), .o_stray_term(ca_st), .o_beats(ca_beats),
        .o_last_seq(ca_last), .o_in_frame(ca_in));

    // ---------------- PHY model: re-init on request ----------------
    int reinits = 0;
    always @(posedge sys_a) begin
        if ((a_rreq || b_rreq) && !phy_reinit) begin
            reinits++;
            phy_reinit <= 1'b1;
            fork begin
                wait (!a_rreq && !b_rreq);
                #500 phy_reinit <= 1'b0;
            end join_none
        end
    end

    // goodput measurement on the A->B direction
    logic meas = 1'b0;
    int   ucyc = 0;
    always @(posedge uclk) if (meas) ucyc <= ucyc + 1;

    int fails = 0;
    task automatic check(input bit cond, input string msg);
        if (!cond) begin fails++; $display("%t CHECK FAILED: %s", $time, msg); end
        else $display("%t check ok   : %s", $time, msg);
    endtask

    task automatic drain_and_idle();
        en = 1'b0; rdy = 5'd16;
        #15000;
    endtask

    int b0, b1, ab0, wd0, r0, st0, okb0, oka0;
    initial begin
        #200  arst = 1'b0;
        #300  cable = 1'b1;
        wait (a_link && b_link);

        // ---------- 1. throughput ----------
        en = 1'b1; rdy = 5'd16;
        #3000;
        b0 = cb_beats; meas = 1'b1;
        #20000;
        meas = 1'b0; b1 = cb_beats;
        $display("goodput A->B: %0d beats in %0d user_clk cycles = %0.1f%% of line rate (model ceiling 93.75%%)",
                 b1 - b0, ucyc, 100.0 * (b1 - b0) / ucyc);
        check((b1 - b0) > ucyc * 0.75, "goodput > 75% of line rate");

        // ---------- 2. error marking crosses the link ----------
        ab0 = cb_ab;
        err_req = 1'b1;
        #5000;
        check(cb_ab == ab0 + 1, "frame flagged aborted on A arrives flagged (tuser) on B");

        // ---------- 3. oversize ----------
        big_req = 1'b1;
        #5000;

        // ---------- 4. heavy backpressure ----------
        rdy = 5'd4;
        #40000;
        check(a_ovf == 0 && b_ovf == 0, "no RX overflow under 25% backpressure");
        check(ca_err == 0 && cb_err == 0, "no corruption under backpressure");
        check(a_wd == 0 && b_wd == 0, "no false watchdog trips under heavy backpressure");

        // ---------- 5. link drops ----------
        rdy = 5'd8; allow_gap = 1'b1;
        #4000  cable = 1'b0;
        #3000  cable = 1'b1;
        #10000 rdy = 5'd16;
        #2000  cable = 1'b0;
        #1500  cable = 1'b1;
        #30000;

        // ---------- 6. lost credits -> TX watchdog -> link reset ----------
        wd0 = a_wd; r0 = reinits; okb0 = cb_ok;
        force dut_a.tx_credits = 17'd0;            // credits vanish: A can never send again
        #(WATCHDOG_CYCLES * 3.1 * 2);
        release dut_a.tx_credits;
        #20000;
        check(a_wd > wd0, "A's TX watchdog fired on the credit deadlock");
        check(reinits > r0, "link reset requested and performed");
        check(cb_ok > okb0 + 50, "traffic A->B flows again after the reset");

        // ---------- 7. RX stuck mid-frame -> RX watchdog ----------
        drain_and_idle();
        wd0 = b_wd; r0 = reinits; st0 = cb_st;
        force dut_b.rx_state[2:0] = 3'd2;               // RX_IN_FRAME with nothing arriving
        #20;
        release dut_b.rx_state[2:0];
        #(WATCHDOG_CYCLES * 6.2 + 3000);                        // user_clk period is 6.2 ns
        check(b_wd > wd0, "B's RX watchdog fired on a frame that never finished");
        check(cb_st == st0 + 1, "the open frame was closed with a terminator (tuser)");
        check(reinits > r0, "link reset requested");
        #5000;

        // ---------- 8. illegal FSM encodings ----------
        force dut_a.tx_state[2:0] = 3'd7;
        force dut_b.rx_state[2:0] = 3'd7;
        #20;
        release dut_a.tx_state[2:0];
        release dut_b.rx_state[2:0];
        #200;
        check(dut_a.tx_state <= 3'd5 && dut_b.rx_state <= 3'd3, "FSMs returned to legal states");
        okb0 = cb_ok; oka0 = ca_ok;
        en = 1'b1;
        #20000;
        check(cb_ok > okb0 + 50 && ca_ok > oka0 + 50, "traffic flows both ways after illegal-state recovery");
        #30000 allow_gap = 1'b0;
        #10000;

        // ---------- 9. drain ----------
        en = 1'b0;
        #30000;
        $display("A->B: sent %0d frames, received %0d ok, %0d aborted", ga_frames, cb_ok, cb_ab);
        $display("B->A: sent %0d frames, received %0d ok, %0d aborted", gb_frames, ca_ok, ca_ab);
        $display("counters A: trunc=%0d ovf=%0d flush=%0d oversize=%0d wdog=%0d", a_trunc, a_ovf, a_flush, a_over, a_wd);
        $display("counters B: trunc=%0d ovf=%0d flush=%0d oversize=%0d wdog=%0d", b_trunc, b_ovf, b_flush, b_over, b_wd);

        check(ca_err == 0 && cb_err == 0, "no data corruption in either direction");
        check(a_ovf == 0 && b_ovf == 0, "RX overflow counters are 0");
        check(!ga_mid && !gb_mid && !ca_in && !cb_in, "all frames complete, nothing stuck mid-frame");
        check(cb_last == ga_seq - 1, "last A frame arrived at B");
        check(ca_last == gb_seq - 1, "last B frame arrived at A");
        check(a_over == 1 && b_over == 0, "oversize frame detected exactly once");

        if (fails == 0) $display("TEST PASSED: tb_snn_link_bridge");
        else            $display("TEST FAILED: tb_snn_link_bridge (%0d checks failed)", fails);
        $finish;
    end

    initial begin
        #3_000_000;
        $display("TEST FAILED: tb_snn_link_bridge timeout");
        $finish;
    end
endmodule
