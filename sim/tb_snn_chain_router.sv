// ---------------------------------------------------------------------------
// tb_snn_chain_router
// Random frames on all three inputs (local, link A, link B) with every kind
// of destination: this node, IDs on both sides of the master, broadcast,
// hop-local, and undeliverable ones. Random backpressure on every output.
// An independent model of the routing rules predicts where each frame must
// go: it builds the chain layout board by board (IDs alternate between the
// master's sides, then the longer side continues) instead of using the
// package formula. The scoreboard checks every frame arrives intact, in
// order per input->output pair, exactly where predicted, and that drops are
// counted. Configurations: layout 5 3 1 (0) 2 4 seen from a side-A board,
// with mirrored cabling, from the end of side B, from the master in the
// middle; the master at a chain end; an uneven 4 + 1 layout; and before
// enumeration (ID not valid).
// Fault phases (directed):
//   * a sender dies mid-frame -> watchdog aborts: the output gets a
//     terminator (tlast=1, tuser=1), the late remainder is discarded, and
//     the next frame goes through intact (unicast and broadcast)
//   * an output is forced "owned" by an idle input (orphan) -> released
//   * input FSMs forced to every non-reset state and to the illegal
//     encodings (5..7 -> RESET) with garbage -> traffic recovers
// ---------------------------------------------------------------------------
`timescale 1ns/1ps
module tb_snn_chain_router import snn_pkg::*;;
    logic clk = 0, rst = 1;
    always #5 clk = ~clk;

    logic [7:0] node_id = 8'd5;
    logic       node_id_valid = 1'b1;
    logic [1:0] upstream_port = PORT_A, downstream_port = PORT_B, link_up = 2'b11;
    logic [7:0] side_a_count = 8'd3, side_b_count = 8'd2;   //! chain layout under test

    localparam int WD = 200;
    logic [2:0][63:0] i_data;
    logic [2:0]       i_last, i_valid, i_ready;
    logic [2:0]       i_user = 3'b000;
    logic [2:0][63:0] o_data;
    logic [2:0]       o_last, o_valid, o_ready, o_user;
    logic [1:0]       local_out_source_port;
    logic [15:0]      dropped_frame_count, forwarded_frame_count, aborted_frame_count;
    logic             watchdog_expired_pulse;
    logic             manual = 1'b0;      // directed phases drive the inputs

    snn_chain_router #(.WATCHDOG_CYCLES(WD)) dut (
        .i_clk(clk), .i_rst(rst), .i_node_id(node_id), .i_node_id_valid(node_id_valid),
        .i_upstream_port(upstream_port), .i_downstream_port(downstream_port), .i_link_up(link_up),
        .i_side_a_count(side_a_count), .i_side_b_count(side_b_count),
        .i_local_in_tdata(i_data[0]), .i_local_in_tlast(i_last[0]), .i_local_in_tuser(i_user[0]), .i_local_in_tvalid(i_valid[0]), .o_local_in_tready(i_ready[0]),
        .o_local_out_tdata(o_data[0]), .o_local_out_tlast(o_last[0]), .o_local_out_tuser(o_user[0]), .o_local_out_source_port(local_out_source_port),
        .o_local_out_tvalid(o_valid[0]), .i_local_out_tready(o_ready[0]),
        .i_link_a_in_tdata(i_data[1]), .i_link_a_in_tlast(i_last[1]), .i_link_a_in_tuser(i_user[1]), .i_link_a_in_tvalid(i_valid[1]), .o_link_a_in_tready(i_ready[1]),
        .o_link_a_out_tdata(o_data[1]), .o_link_a_out_tlast(o_last[1]), .o_link_a_out_tuser(o_user[1]), .o_link_a_out_tvalid(o_valid[1]), .i_link_a_out_tready(o_ready[1]),
        .i_link_b_in_tdata(i_data[2]), .i_link_b_in_tlast(i_last[2]), .i_link_b_in_tuser(i_user[2]), .i_link_b_in_tvalid(i_valid[2]), .o_link_b_in_tready(i_ready[2]),
        .o_link_b_out_tdata(o_data[2]), .o_link_b_out_tlast(o_last[2]), .o_link_b_out_tuser(o_user[2]), .o_link_b_out_tvalid(o_valid[2]), .i_link_b_out_tready(o_ready[2]),
        .o_dropped_frame_count(dropped_frame_count), .o_forwarded_frame_count(forwarded_frame_count), .o_aborted_frame_count(aborted_frame_count), .o_watchdog_expired_pulse(watchdog_expired_pulse));

    // ---------------- reference chain layout: walk outward, hand out IDs ----------------
    // model_side[id]: 0 = side A, 1 = side B (only meaningful for 1..a+b)
    logic model_side [256];
    task automatic build_layout();
        int next_id, pos_a, pos_b;
        for (int i = 0; i < 256; i++) model_side[i] = 1'b0;
        next_id = 1; pos_a = 0; pos_b = 0;
        // one ring of distance at a time: side A first, then side B
        while (pos_a < side_a_count || pos_b < side_b_count) begin
            if (pos_a < side_a_count) begin model_side[next_id] = 1'b0; next_id++; pos_a++; end
            if (pos_b < side_b_count) begin model_side[next_id] = 1'b1; next_id++; pos_b++; end
        end
    endtask

    // ---------------- reference routing model (from the spec text) ----------------
    function automatic logic [2:0] model_route(input int p, input logic [7:0] dst, input logic hop);
        logic [2:0] up;
        logic [1:0] dir;
        logic       dst_side;
        up = {link_up[1], link_up[0], 1'b1};
        if (hop) begin
            if (p != 0) return 3'b001;
            if (dst == 1 && link_up[0]) return 3'b010;
            if (dst == 2 && link_up[1]) return 3'b100;
            return 3'b000;
        end
        if (!node_id_valid) return 3'b000;
        if (dst == 8'hFF) return (p == 0) ? up : (up & ~(3'b001 << p));
        if (dst == node_id) return 3'b001;
        // beyond the chain: such an ID is counted on the longer side (B only if strictly longer)
        dst_side = (dst > side_a_count + side_b_count) ? (side_b_count > side_a_count) : model_side[dst];
        if (node_id == 0)                                       dir = dst_side ? PORT_B : PORT_A;
        else if (dst_side == model_side[node_id] && dst > node_id) dir = downstream_port;
        else                                                    dir = upstream_port;
        if (dir == 0 || dir == p || !up[dir]) return 3'b000;
        return 3'b001 << dir;
    endfunction

    // ---------------- scoreboard: 9 ordered queues (input p -> output q) ----------------
    localparam int QL = 4096;
    int exq [9][QL];
    int exlen [9][QL];
    int qh [9], qt [9];
    int exp_drops = 0, errors = 0, frames_in = 0, frames_out = 0;

    task automatic err(input string m);
        errors++;
        if (errors <= 10) $display("%t ERROR %s", $time, m);
    endtask

    // ---------------- generators (one per input) ----------------
    integer gs = 12345;
    logic   gen_en = 1'b0;
    int     gseq [3];
    int     gbeat [3];
    int     glen [3];
    logic [2:0] gbusy;



    function automatic logic [7:0] pick_dst(input integer r);
        case (r % 8)
            0:    return node_id;
            1:    return 8'hFF;           // broadcast
            2:    return 8'd1;            // HOP target A (if hop) / side A next to the master
            3:    return 8'd2;            // HOP target B (if hop) / side B next to the master
            4:    return 8'd0;            // the master
            default: return 8'((r >> 8) % 9);   // any ID 0..8, including beyond the chain
        endcase
    endfunction

    logic [7:0] d;
    logic       hp;
    logic [2:0] rmask;
    integer     r;

    always @(posedge clk) if (!manual) begin
        for (int p = 0; p < 3; p++) begin
            if (rst) begin
                i_valid[p] <= 1'b0; i_last[p] <= 1'b0; i_data[p] <= '0;
                gseq[p] = 0; gbeat[p] = 0; glen[p] = 0; gbusy[p] = 1'b0;
            end else begin
                if (i_valid[p] && i_ready[p]) begin
                    if (i_last[p]) begin gbusy[p] = 1'b0; gbeat[p] = 0; end
                    else gbeat[p] = gbeat[p] + 1;
                end
                if (!i_valid[p] || i_ready[p]) begin
                    if ((gbusy[p] || gen_en) && ({$random(gs)} % 4) != 0) begin
                        i_valid[p] <= 1'b1;
                        if (!gbusy[p]) begin
                            gbusy[p] = 1'b1;
                            gseq[p]  = gseq[p] + 1;
                            glen[p]  = {$random(gs)} % 6;
                            r  = $random(gs);
                            hp = ({$random(gs)} % 7) == 0;
                            d  = pick_dst({r});
                            i_data[p] <= {(hp ? 8'h11 : 8'h10), d, 8'(p), 8'(glen[p]), 8'(p), 24'(gseq[p])};
                            i_last[p] <= (glen[p] == 0);
                            // predict destinations
                            rmask = model_route(p, d, hp);
                            frames_in++;
                            if (rmask == 3'b000) exp_drops++;
                            for (int q = 0; q < 3; q++) if (rmask[q]) begin
                                exq[p*3+q][qt[p*3+q] % QL]   = gseq[p];
                                exlen[p*3+q][qt[p*3+q] % QL] = glen[p];
                                qt[p*3+q]++;
                            end
                        end else begin
                            i_data[p] <= {8'(p), 24'(gseq[p]), 32'(gbeat[p])};
                            i_last[p] <= (gbeat[p] == glen[p]);
                        end
                    end else begin
                        i_valid[p] <= 1'b0;
                    end
                end
            end
        end
    end
    // note: header = {type 1, flags(0/1), dst, src=p, len, arg = {p, seq}}

    // ---------------- receivers / checkers ----------------
    integer rseed = 77;
    int     cur_p [3], cur_seq [3], cur_len [3], cur_beat [3];
    logic [2:0] in_fr;
    int     ix;
    logic [63:0] od;
    logic [63:0] cap_d [3][32];
    logic        cap_l [3][32], cap_u [3][32];
    int          cap_n [3];
    initial for (int q = 0; q < 3; q++) cap_n[q] = 0;

    always @(posedge clk) begin
        if (rst) begin
            o_ready <= '0; in_fr = '0;
            for (int q = 0; q < 3; q++) begin cur_beat[q] = 0; end
        end else begin
            for (int q = 0; q < 3; q++) begin
                o_ready[q] <= manual ? 1'b1 : (({$random(rseed)} % 3) != 0);
                if (manual && o_valid[q] && o_ready[q]) begin
                    cap_d[q][cap_n[q] % 32] = o_data[q];
                    cap_l[q][cap_n[q] % 32] = o_last[q];
                    cap_u[q][cap_n[q] % 32] = o_user[q];
                    cap_n[q]++;
                end else if (o_valid[q] && o_ready[q]) begin
                    od = o_data[q];
                    if (!in_fr[q]) begin
                        cur_p[q]   = od[31:24];
                        cur_seq[q] = od[23:0];
                        cur_len[q] = od[39:32];
                        cur_beat[q] = 1;
                        if (q == 0 && local_out_source_port != cur_p[q]) err($sformatf("local_out_source_port %0d != input %0d", local_out_source_port, cur_p[q]));
                        ix = cur_p[q] * 3 + q;
                        if (qh[ix] == qt[ix])
                            err($sformatf("output %0d got frame %0d from input %0d that should not be here", q, cur_seq[q], cur_p[q]));
                        else if (exq[ix][qh[ix] % QL] != cur_seq[q])
                            err($sformatf("output %0d from input %0d: got seq %0d expected %0d (order)",
                                          q, cur_p[q], cur_seq[q], exq[ix][qh[ix] % QL]));
                        else if (exlen[ix][qh[ix] % QL] != cur_len[q])
                            err("length mismatch");
                        if (qh[ix] != qt[ix]) qh[ix]++;
                        if (o_last[q] != (cur_len[q] == 0)) err("tlast wrong on header");
                        if (o_last[q]) frames_out++; else in_fr[q] = 1'b1;
                    end else begin
                        if (od != {8'(cur_p[q]), 24'(cur_seq[q]), 32'(cur_beat[q])})
                            err($sformatf("payload corrupted on output %0d", q));
                        if (o_last[q] != (cur_beat[q] == cur_len[q])) err("tlast wrong on payload");
                        cur_beat[q]++;
                        if (o_last[q]) begin in_fr[q] = 1'b0; frames_out++; end
                    end
                end
            end
        end
    end

    // ---------------- directed helpers ----------------
    task automatic drive(input int p, input logic [63:0] d, input logic l);
        @(posedge clk); #1;
        i_data[p] = d; i_last[p] = l; i_valid[p] = 1;
        @(posedge clk);
        while (!i_ready[p]) @(posedge clk);
        #1 i_valid[p] = 0;
    endtask

    task automatic send_frame(input int p, input logic [7:0] dst, input int n);
        drive(p, mk_hdr(PKT_SPIKE, dst, 8'(p), 8'(n), 32'hF00D), n == 0);
        for (int i = 1; i <= n; i++) drive(p, 64'hBEEF_0000 + i, i == n);
    endtask

    // header + 2 of 5 payload beats, then the sender stalls past the watchdog
    task automatic abort_case(input int p, input logic [7:0] dst, input logic [2:0] outs, input string tag);
        int n0 [3];
        int ab0;
        for (int q = 0; q < 3; q++) n0[q] = cap_n[q];
        ab0 = aborted_frame_count;
        drive(p, mk_hdr(PKT_SPIKE, dst, 8'(p), 8'd5, 32'hDEAD), 1'b0);
        drive(p, 64'h1, 1'b0);
        drive(p, 64'h2, 1'b0);
        repeat (WD + 50) @(posedge clk);                      // sender is dead
        for (int q = 0; q < 3; q++) if (outs[q]) begin
            if (cap_n[q] != n0[q] + 4)
                err($sformatf("[%s] output %0d got %0d beats, expected header+2+terminator", tag, q, cap_n[q] - n0[q]));
            else if (!cap_l[q][(cap_n[q] - 1) % 32] || !cap_u[q][(cap_n[q] - 1) % 32])
                err($sformatf("[%s] output %0d: last beat is not a terminator (tlast+tuser)", tag, q));
        end
        if (aborted_frame_count != ab0 + 1) err($sformatf("[%s] abort not counted", tag));
        // the dead sender comes back with the rest of its frame: must be discarded
        for (int q = 0; q < 3; q++) n0[q] = cap_n[q];
        drive(p, 64'h3, 1'b0);
        drive(p, 64'h4, 1'b0);
        drive(p, 64'h5, 1'b1);
        repeat (10) @(posedge clk);
        for (int q = 0; q < 3; q++) if (cap_n[q] != n0[q]) err($sformatf("[%s] remainder of dead frame leaked", tag));
        // next frame is clean
        for (int q = 0; q < 3; q++) n0[q] = cap_n[q];
        send_frame(p, dst, 2);
        repeat (10) @(posedge clk);
        for (int q = 0; q < 3; q++) if (outs[q]) begin
            if (cap_n[q] != n0[q] + 3 || cap_u[q][(cap_n[q] - 1) % 32])
                err($sformatf("[%s] next frame on output %0d not delivered cleanly", tag, q));
        end
        $display("[fault] %s: sender died mid-frame -> terminator, remainder discarded, next frame clean", tag);
    endtask

    // ---------------- phases ----------------
    task automatic run_phase(input string name, input int cycles);
        int pending, drops0;
        drops0 = dropped_frame_count; exp_drops = 0;
        gen_en = 1'b1;
        repeat (cycles) @(posedge clk);
        gen_en = 1'b0;
        repeat (200) @(posedge clk);          // drain
        pending = 0;
        for (int k = 0; k < 9; k++) pending += (qt[k] - qh[k]);
        if (pending != 0) err($sformatf("[%s] %0d frames never arrived", name, pending));
        if (dropped_frame_count - drops0 != exp_drops)
            err($sformatf("[%s] drop counter %0d, expected %0d", name, dropped_frame_count - drops0, exp_drops));
        $display("[%s] frames in %0d, deliveries %0d, drops %0d, errors so far %0d",
                 name, frames_in, frames_out, exp_drops, errors);
    endtask

    initial begin
        for (int k = 0; k < 9; k++) begin qh[k] = 0; qt[k] = 0; end
        repeat (3) @(posedge clk);
        rst = 0;

        // layout 5 3 1 (0) 2 4: board 3 on side A, A faces the master, B faces outward
        side_a_count = 8'd3; side_b_count = 8'd2; build_layout();
        node_id = 8'd3; node_id_valid = 1; upstream_port = PORT_A; downstream_port = PORT_B; link_up = 2'b11;
        run_phase("side A, middle", 4000);

        // mirrored cabling: B faces the master
        upstream_port = PORT_B; downstream_port = PORT_A;
        run_phase("side A, mirrored cabling", 3000);

        // end of side B (board 4): B is down, nothing further out
        node_id = 8'd4; upstream_port = PORT_A; downstream_port = PORT_NONE; link_up = 2'b01;
        run_phase("end of side B", 3000);

        // the master in the middle: picks link A or B by the destination's side
        node_id = 8'd0; upstream_port = PORT_NONE; downstream_port = PORT_NONE; link_up = 2'b11;
        run_phase("master in the middle", 3000);

        // the master at a chain end (old layout): everything on side B
        side_a_count = 8'd0; side_b_count = 8'd5; build_layout(); link_up = 2'b10;
        run_phase("master at a chain end", 3000);

        // uneven 4 + 1 layout [5][4][3][1](0)[2]: board 4 is on side A past the alternating part
        side_a_count = 8'd4; side_b_count = 8'd1; build_layout();
        node_id = 8'd4; upstream_port = PORT_B; downstream_port = PORT_A; link_up = 2'b11;
        run_phase("uneven layout, side A tail", 3000);

        // not yet enumerated: only HOP frames get through
        node_id = 8'hFF; node_id_valid = 0; link_up = 2'b11;
        run_phase("before enumeration", 2000);

        // ================= fault phases (directed) =================
        node_id = 8'd5; node_id_valid = 1; upstream_port = PORT_A; downstream_port = PORT_B; link_up = 2'b11;
        repeat (50) @(posedge clk);
        manual = 1'b1;
        for (int p = 0; p < 3; p++) begin i_valid[p] = 0; i_last[p] = 0; i_user[p] = 0; end
        repeat (5) @(posedge clk);

        // ---- sender on link A dies after 2 of 5 payload beats (unicast to local) ----
        abort_case(1, 8'd5, 3'b001, "unicast");
        // ---- broadcast from link A (local + link B) dies mid-frame ----
        abort_case(1, 8'hFF, 3'b101, "broadcast");

        // ---- orphan: output B marked owned by idle input 1 ----
        force dut.output_owned = 3'b100;
        @(posedge clk); #1;
        release dut.output_owned;
        repeat (3) @(posedge clk);
        if (dut.output_owned != 3'b000) err("orphaned output was not released");
        else $display("[fault] orphaned output released");

        // ---- every input FSM forced into FORWARD/ABORT/DISCARD with no frame, then the illegal encodings ----
        for (int st = int'(ROUTER_INPUT_FORWARD); st < 8; st++) begin
            @(negedge clk);                    // upset: deposit garbage state
            dut.input_state[0] = router_input_state_e'(st); dut.input_state[1] = router_input_state_e'(st); dut.input_state[2] = router_input_state_e'(st);
            repeat (2 * WD + 50) @(posedge clk);
            send_frame(2, 8'd5, 2);           // must still get through
            repeat (20) @(posedge clk);
        end
        if (cap_n[0] < 3 || !cap_l[0][(cap_n[0] - 1) % 32] || cap_u[0][(cap_n[0] - 1) % 32])
            err("traffic did not recover after forced FSM states");
        else $display("[fault] router recovered from forced FSM states");
        manual = 1'b0;

        if (errors == 0) $display("TEST PASSED: tb_snn_chain_router");
        else             $display("TEST FAILED: tb_snn_chain_router (%0d errors)", errors);
        $finish;
    end
endmodule
