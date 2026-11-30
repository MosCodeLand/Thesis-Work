// ---------------------------------------------------------------------------
// tb_snn_node_controller
// Directed tests of the node protocol engine, as a daughter and as a master,
// with random backpressure on every output stream.
//
// Daughter, normal operation:
//   ENUM handling (both cabling directions, side end, provisional ID),
//   SET_NUM -> ID from {side, position} (balanced and uneven layouts), JOB_ASSIGN /
//   RELEASE, weight writes, LOAD_END waits for memory, spikes to the core,
//   TICK filtering by job, DONE strictly after the core's spikes, counters
// Daughter, faults (every watchdog path + illegal states):
//   aborted weight frame -> LOAD_ACK error; memory stuck -> frame dropped,
//   LOAD_ACK error; core stops accepting -> frame dropped, terminator owed
//   and delivered; core never finishes a timestep -> DONE with error; core
//   stalls mid-frame -> terminator sent, remainder discarded; forced illegal
//   FSM states recover; link change -> TOPO_CHANGE to the master
// Master:
//   auto enumeration of one side or both (side A, then side B), ENUM_DONE ->
//   next side / SET_NUM(side counts), enum retry when ENUM_DONE never
//   comes, re-enumeration on link change / TOPO_CHANGE, events to the barrier
//   (incl. error flag), TICK broadcast, host stream in/out, illegal state
// ---------------------------------------------------------------------------
`timescale 1ns/1ps

module node_controller_test_harness import snn_pkg::*; #(
    parameter bit IS_MASTER = 1'b0
)(
    output logic o_finished,
    output int   o_fails
);
    localparam int WATCHDOG_CYCLES               = 200;   // stream watchdog
    localparam int TICK_WATCHDOG_CYCLES          = 600;   // core timestep watchdog
    localparam int ENUMERATION_WATCHDOG_CYCLES   = 400;   // enumeration watchdog
    localparam int AUTO_ENUMERATION_DELAY_CYCLES = 20;    // auto-enumeration delay

    logic clk = 0, rst = 1;
    always #5 clk = ~clk;

    logic [1:0]  link_up = 2'b00;
    logic [63:0] rx_tdata = 0;
    logic        rx_tlast = 0, rx_tuser = 0, rx_tvalid = 0, rx_tready;
    logic [1:0]  rx_source_port = 0;
    logic [63:0] tx_tdata;
    logic        tx_tlast, tx_tuser, tx_tvalid, tx_tready;
    logic [7:0]  node_id, num_nodes, enumeration_write_node_id, enumeration_write_num_nodes;
    logic        node_id_valid, enumeration_done, enumeration_start = 0, enumeration_write_pulse;
    logic [1:0]  upstream_port, downstream_port;
    logic [7:0]  side_a_count, side_b_count;
    logic [31:0] cfg_job_id = 0, job_write_id, job_write_neurons, job_write_synapses;
    logic        job_write_pulse;
    logic [63:0] core_in_tdata, core_out_tdata = 0;
    logic        core_in_tlast, core_in_tuser, core_in_tvalid, core_in_tready;
    logic        core_out_tlast = 0, core_out_tvalid = 0, core_out_tready;
    logic        core_tick_pulse, core_tick_done = 0, mid_timestep;
    logic [31:0] core_tick_timestep;
    logic        weight_write_valid, weight_write_ready, weight_memory_idle = 1;
    logic [63:0] weight_write_addr, weight_write_data;
    logic [63:0] host_in_tdata = 0, host_out_tdata;
    logic        host_in_tlast = 0, host_in_tvalid = 0, host_in_tready;
    logic        host_out_tlast, host_out_tuser, host_out_tvalid, host_out_tready;
    logic        barrier_tick_valid = 0, barrier_tick_ready;
    logic [31:0] barrier_tick_job_id = 0, barrier_tick_timestep = 0;
    logic        barrier_event_valid, barrier_event_error;
    logic [7:0]  barrier_event_opcode, barrier_event_source_node;
    logic [31:0] barrier_event_job_id, barrier_event_value;
    logic [63:0] barrier_event_frame_counts;
    logic        host_out_frame_pulse;
    logic [15:0] rx_drop_count, tick_overrun_count;
    logic [4:0]  watchdog_events;

    snn_node_controller #(
        .IS_MASTER                    (IS_MASTER),
        .AUTO_ENUMERATION_DELAY_CYCLES(AUTO_ENUMERATION_DELAY_CYCLES),
        .WATCHDOG_CYCLES              (WATCHDOG_CYCLES),
        .TICK_WATCHDOG_CYCLES         (TICK_WATCHDOG_CYCLES),
        .ENUMERATION_WATCHDOG_CYCLES  (ENUMERATION_WATCHDOG_CYCLES)
    ) dut (
        .i_clk(clk), .i_rst(rst), .i_link_up(link_up),
        .i_rx_tdata(rx_tdata), .i_rx_tlast(rx_tlast), .i_rx_tuser(rx_tuser), .i_rx_source_port(rx_source_port),
        .i_rx_tvalid(rx_tvalid), .o_rx_tready(rx_tready),
        .o_tx_tdata(tx_tdata), .o_tx_tlast(tx_tlast), .o_tx_tuser(tx_tuser), .o_tx_tvalid(tx_tvalid), .i_tx_tready(tx_tready),
        .o_node_id(node_id), .o_node_id_valid(node_id_valid), .o_num_nodes(num_nodes), .o_upstream_port(upstream_port), .o_downstream_port(downstream_port),
        .o_side_a_count(side_a_count), .o_side_b_count(side_b_count),
        .o_enumeration_done(enumeration_done), .i_enumeration_start(enumeration_start), .o_enumeration_write_pulse(enumeration_write_pulse), .o_enumeration_write_node_id(enumeration_write_node_id), .o_enumeration_write_num_nodes(enumeration_write_num_nodes),
        .i_cfg_job_id(cfg_job_id), .o_job_write_pulse(job_write_pulse), .o_job_write_id(job_write_id), .o_job_write_neurons(job_write_neurons), .o_job_write_synapses(job_write_synapses),
        .o_core_in_tdata(core_in_tdata), .o_core_in_tlast(core_in_tlast), .o_core_in_tuser(core_in_tuser),
        .o_core_in_tvalid(core_in_tvalid), .i_core_in_tready(core_in_tready),
        .i_core_out_tdata(core_out_tdata), .i_core_out_tlast(core_out_tlast), .i_core_out_tvalid(core_out_tvalid),
        .o_core_out_tready(core_out_tready),
        .o_core_tick_pulse(core_tick_pulse), .o_core_tick_timestep(core_tick_timestep), .i_core_tick_done(core_tick_done), .o_mid_timestep(mid_timestep),
        .o_weight_write_valid(weight_write_valid), .o_weight_write_addr(weight_write_addr), .o_weight_write_data(weight_write_data), .i_weight_write_ready(weight_write_ready), .i_weight_memory_idle(weight_memory_idle),
        .i_host_in_tdata(host_in_tdata), .i_host_in_tlast(host_in_tlast), .i_host_in_tvalid(host_in_tvalid),
        .o_host_in_tready(host_in_tready),
        .o_host_out_tdata(host_out_tdata), .o_host_out_tlast(host_out_tlast), .o_host_out_tuser(host_out_tuser),
        .o_host_out_tvalid(host_out_tvalid), .i_host_out_tready(host_out_tready),
        .i_barrier_tick_valid(barrier_tick_valid), .o_barrier_tick_ready(barrier_tick_ready), .i_barrier_tick_job_id(barrier_tick_job_id), .i_barrier_tick_timestep(barrier_tick_timestep),
        .o_barrier_event_valid(barrier_event_valid), .o_barrier_event_opcode(barrier_event_opcode), .o_barrier_event_source_node(barrier_event_source_node), .o_barrier_event_error(barrier_event_error),
        .o_barrier_event_job_id(barrier_event_job_id), .o_barrier_event_value(barrier_event_value),
        .o_barrier_event_frame_counts(barrier_event_frame_counts), .o_host_out_frame_pulse(host_out_frame_pulse),
        .o_rx_drop_count(rx_drop_count), .o_tick_overrun_count(tick_overrun_count), .o_watchdog_events(watchdog_events));

    // ---------------- random ready on every output (with fault overrides) ----------------
    logic core_dead = 0, mem_dead = 0;
    integer seed = IS_MASTER ? 31 : 13;
    always @(posedge clk) begin
        tx_tready       <= ({$random(seed)} % 3) != 0;
        core_in_tready  <= !core_dead && (({$random(seed)} % 3) != 0);
        weight_write_ready        <= !mem_dead  && (({$random(seed)} % 3) != 0);
        host_out_tready <= ({$random(seed)} % 3) != 0;
    end

    // ---------------- captures ----------------
    logic [63:0] txd [512];  logic txl [512], txu [512];  int tx_n = 0;
    logic [63:0] cid [256];  logic cil [256], ciu [256];  int ci_n = 0;
    logic [63:0] hod [256];  int ho_n = 0;
    logic [63:0] wra [256], wrd [256];                    int wr_n = 0;
    int          tick_n = 0, enumeration_write_count = 0, job_write_count = 0, ev_n = 0, host_out_frames = 0;
    int          watchdog_event_count [5];
    logic [31:0] last_tick_t;
    logic [7:0]  ev_op [32], ev_src [32];
    logic        ev_err [32];
    logic [31:0] ev_job [32], ev_val [32];
    logic [63:0] ev_counts [32];
    initial for (int k = 0; k < 5; k++) watchdog_event_count[k] = 0;

    always @(posedge clk) begin
        if (tx_tvalid && tx_tready)           begin txd[tx_n] = tx_tdata; txl[tx_n] = tx_tlast; txu[tx_n] = tx_tuser; tx_n++; end
        if (core_in_tvalid && core_in_tready) begin cid[ci_n] = core_in_tdata; cil[ci_n] = core_in_tlast; ciu[ci_n] = core_in_tuser; ci_n++; end
        if (host_out_tvalid && host_out_tready) begin hod[ho_n] = host_out_tdata; ho_n++; end
        if (weight_write_valid && weight_write_ready)             begin wra[wr_n] = weight_write_addr; wrd[wr_n] = weight_write_data; wr_n++; end
        if (core_tick_pulse) begin tick_n++; last_tick_t = core_tick_timestep; end
        if (enumeration_write_pulse) enumeration_write_count++;
        if (job_write_pulse) begin job_write_count++; cfg_job_id <= job_write_id; end
        for (int k = 0; k < 5; k++) if (watchdog_events[k]) watchdog_event_count[k]++;
        if (barrier_event_valid) begin
            ev_op[ev_n] = barrier_event_opcode; ev_src[ev_n] = barrier_event_source_node; ev_err[ev_n] = barrier_event_error;
            ev_job[ev_n] = barrier_event_job_id; ev_val[ev_n] = barrier_event_value;
            ev_counts[ev_n] = barrier_event_frame_counts; ev_n++;
        end
        if (host_out_frame_pulse) host_out_frames++;
    end

    // ---------------- helpers ----------------
    string role;
    initial role = IS_MASTER ? "master  " : "daughter";
    task automatic chk(input bit c, input string m);
        if (!c) begin o_fails++; $display("%t [%s] FAIL %s", $time, role, m); end
        else $display("[%s] ok   %s", role, m);
    endtask

    logic [63:0] fb [16];      // frame build buffer
    logic        fu [16];      // tuser per beat
    task automatic send(input logic [1:0] src, input int n);
        for (int i = 0; i < n; i++) begin
            @(posedge clk); #1;
            rx_tdata = fb[i]; rx_tlast = (i == n - 1) || fu[i]; rx_tuser = fu[i]; rx_source_port = src; rx_tvalid = 1;
            @(posedge clk);
            while (!rx_tready) @(posedge clk);
            #1 rx_tvalid = 0; rx_tuser = 0;
            if (fu[i]) i = n;          // a terminator ends the frame
        end
        for (int i = 0; i < 16; i++) fu[i] = 0;
    endtask
    initial for (int i = 0; i < 16; i++) fu[i] = 0;

    task automatic idle(input int n);
        repeat (n) @(posedge clk);
    endtask

    task automatic core_beat(input logic [63:0] d, input logic l);
        @(posedge clk); #1;
        core_out_tdata = d; core_out_tlast = l; core_out_tvalid = 1;
        @(posedge clk); while (!core_out_tready) @(posedge clk);
        #1 core_out_tvalid = 0;
    endtask

    task automatic pulse_done();
        @(posedge clk); #1 core_tick_done = 1; @(posedge clk); #1 core_tick_done = 0;
    endtask

    function automatic logic [63:0] ctrl(input logic [7:0] op, input logic [7:0] src, input logic [23:0] param,
                                         input logic [7:0] len);
        return mk_ctrl(op, 1'b0, 8'd0, src, len, param);
    endfunction

    // find the next control frame with opcode op at or after index from; -1 if none
    function automatic int find_op(input int from, input logic [7:0] op);
        snn_hdr_t hh;
        for (int k = from; k < tx_n; k++) begin
            hh = txd[k];
            if (hh.ptype == PKT_CTRL && hh.arg[31:24] == op && !txu[k]) return k;
        end
        return -1;
    endfunction

    snn_hdr_t th;
    int       n0, n1, c0, k, watchdog_event_count_before [5];

    // ==================================================================
    initial begin
        o_finished = 0; o_fails = 0;
        repeat (3) @(posedge clk);
        chk(dut.rx_state == 0 && dut.tx_state == 0 && dut.tick_state == 0 && dut.enumeration_state == 0,
            "all four FSMs sit in their RESET state while rst is high");
        #1 rst = 0;
        idle(5);
        chk(dut.rx_state == 1 && dut.tx_state == 1 && dut.tick_state == 1 && dut.enumeration_state == 1,
            "all four FSMs in idle after reset release");

        if (!IS_MASTER) begin
            // ==================== normal operation ====================
            #1 link_up = 2'b11;
            fb[0] = mk_ctrl(OP_ENUM, 1'b1, 8'd1, 8'd0, 8'd0, {15'd0, SIDE_A, 8'd2});     // side A, position 2
            send(PORT_B, 1); idle(20);
            chk(node_id == NODE_PENDING && node_id_valid && upstream_port == PORT_B && downstream_port == PORT_A,
                "ENUM(side A, position 2) from link B: provisional ID, upstream=B, downstream=A");
            th = txd[0];
            chk(tx_n == 1 && th.arg[31:24] == OP_ENUM && th.flags[0] && th.dst == 8'd1 && th.arg[8] == SIDE_A && th.arg[7:0] == 8'd3,
                "forwards ENUM(side A, position 3) out of link A");
            chk(enumeration_write_count == 0, "no ID written to the config registers before SET_NUM");

            #1 link_up = 2'b01;                                   // (before re-enumeration)
            fb[0] = mk_ctrl(OP_ENUM, 1'b1, 8'd2, 8'd0, 8'd0, {15'd0, SIDE_B, 8'd2});     // side B, position 2
            send(PORT_A, 1); idle(20);
            chk(node_id == NODE_PENDING && upstream_port == PORT_A && downstream_port == PORT_NONE,
                "ENUM at the end of side B: provisional ID, nothing further out");
            k = find_op(1, OP_ENUM_DONE); th = txd[k];
            chk(k >= 0 && th.dst == 8'd0 && th.src == NODE_PENDING && th.arg[8] == SIDE_B && th.arg[7:0] == 8'd2,
                "side end reports ENUM_DONE(side B, 2 boards)");

            // layout 5 3 1 (0) 2 4: side B position 2 is ID 4
            fb[0] = mk_ctrl(OP_SET_NUM, 1'b0, 8'hFF, 8'd0, 8'd0, {8'd0, 8'd2, 8'd3});
            send(PORT_A, 1); idle(5);
            chk(num_nodes == 6 && enumeration_done && node_id == 8'd4 && side_a_count == 3 && side_b_count == 2 &&
                enumeration_write_node_id == 8'd4 && enumeration_write_num_nodes == 8'd6,
                "SET_NUM(A 3, B 2): num_nodes=6, ID 4 (layout 5 3 1 0 2 4), written to the config registers");
            // uneven layout 1 + 3: [1] (0) [2] [3] [4] -> side B position 2 is ID 3
            fb[0] = mk_ctrl(OP_SET_NUM, 1'b0, 8'hFF, 8'd0, 8'd0, {8'd0, 8'd3, 8'd1});
            send(PORT_A, 1); idle(5);
            chk(num_nodes == 5 && node_id == 8'd3, "SET_NUM(A 1, B 3): side B continues consecutively -> ID 3");

            fb[0] = ctrl(OP_JOB_ASSIGN, 8'd0, 24'd0, 8'd2); fb[1] = {32'd5, 32'd100}; fb[2] = {32'd2000, 32'd0};
            send(PORT_A, 3); idle(5);
            chk(job_write_id == 5 && job_write_neurons == 100 && job_write_synapses == 2000, "JOB_ASSIGN -> job 5");

            fb[0] = mk_hdr(PKT_WR, 8'd7, 8'd0, 8'd5, 32'd0); fb[1] = 64'h1000;
            for (int i = 0; i < 4; i++) fb[2+i] = 64'hD0D0_0000_0000_0000 | i;
            send(PORT_A, 6); idle(20);
            chk(wr_n == 4 && wra[0] == 64'h1000 && wra[3] == 64'h1018 && wrd[3] == 64'hD0D0_0000_0000_0003,
                "PKT_WR -> 4 writes at 0x1000..0x1018 in order");

            #1 weight_memory_idle = 0;
            n0 = tx_n;
            fb[0] = ctrl(OP_LOAD_END, 8'd0, 24'd0, 8'd1); fb[1] = {32'd5, 32'd0};
            send(PORT_A, 2); idle(50);
            chk(tx_n == n0, "no LOAD_ACK while weight memory still busy");
            #1 weight_memory_idle = 1; idle(20);
            k = find_op(n0, OP_LOAD_ACK); th = txd[k];
            chk(k >= 0 && th.dst == 0 && !th.arg[CTRL_ERR_BIT] && txd[k+1] == {32'd5, 32'd0},
                "LOAD_ACK(job 5, no error) once memory is idle");

            fb[0] = mk_hdr(PKT_SPIKE, 8'd7, 8'd3, 8'd2, 32'd0) | (64'd1 << (56 + FLAG_COUNTED)); fb[1] = 64'hAAAA; fb[2] = 64'hBBBB;
            send(PORT_B, 3); idle(20);
            chk(ci_n == 3 && cid[2] == 64'hBBBB && cil[2] && !ciu[2], "SPIKE frame passed to the core whole");

            fb[0] = mk_ctrl(OP_TICK, 1'b0, 8'hFF, 8'd0, 8'd1, 24'd0); fb[1] = {32'd9, 32'd11};
            send(PORT_A, 2); idle(10);
            chk(tick_n == 0, "TICK for job 9 ignored");

            fb[1] = {32'd5, 32'd11};
            send(PORT_A, 2); idle(3);
            chk(tick_n == 1 && last_tick_t == 11 && mid_timestep, "TICK(job 5, t=11) -> core_tick_pulse");
            n0 = tx_n;
            for (int f = 0; f < 2; f++)
                for (int b = 0; b < 3; b++)
                    core_beat((b == 0) ? mk_hdr(PKT_SPIKE, 8'd2, 8'd7, 8'd2, f) : {32'hC0DE, 16'(f), 16'(b)}, b == 2);
            pulse_done(); idle(30);
            th = txd[n0 + 6];
            chk(tx_n == n0 + 9 && txd[n0][63:60] == PKT_SPIKE && txd[n0 + 3][63:60] == PKT_SPIKE &&
                th.arg[31:24] == OP_DONE && !th.arg[CTRL_ERR_BIT] && th.len == 8'd2 && txd[n0 + 7] == {32'd5, 32'd11},
                "core spikes leave BEFORE DONE(job 5, t=11)");
            chk(txd[n0][56 + FLAG_COUNTED] && txd[n0 + 3][56 + FLAG_COUNTED] && txd[n0 + 1] == {32'hC0DE, 16'd0, 16'd1},
                "core spike headers leave marked FLAG_COUNTED, payload untouched");
            chk(txd[n0 + 8] == {16'd0, 16'd0, 16'd2, 16'd1},
                $sformatf("DONE frame counts: 2 unicast sent, 1 counted frame received before the TICK (got %h)", txd[n0 + 8]));
            chk(!mid_timestep, "mid_timestep cleared after DONE");

            fb[0] = mk_hdr(PKT_RDREQ, 8'd7, 8'd0, 8'd1, 0); fb[1] = 0;
            send(PORT_A, 2);
            fb[0] = mk_hdr(PKT_OUT, 8'd7, 8'd0, 8'd0, 0);
            send(PORT_A, 1); idle(5);
            chk(rx_drop_count == 2 && ho_n == 0, "unknown type and OUT-on-daughter dropped and counted");

            fb[0] = mk_ctrl(OP_TICK, 1'b0, 8'hFF, 8'd0, 8'd1, 24'd0);
            fb[1] = {32'd5, 32'd12}; send(PORT_A, 2);
            fb[1] = {32'd5, 32'd13}; send(PORT_A, 2);
            idle(3);
            chk(tick_overrun_count == 1, "second TICK before DONE counted as overrun");
            pulse_done(); idle(20);
            k = find_op(n0 + 9, OP_DONE);
            chk(k >= 0 && txd[k + 1] == {32'd5, 32'd13}, "DONE reports the latest timestep (13)");

            // ==================== faults ====================
            for (int i = 0; i < 5; i++) watchdog_event_count_before[i] = watchdog_event_count[i];

            // ---- weight frame aborted upstream -> LOAD_ACK carries the error ----
            fb[0] = ctrl(OP_JOB_ASSIGN, 8'd0, 24'd0, 8'd2); fb[1] = {32'd5, 32'd100}; fb[2] = {32'd2000, 32'd0};
            send(PORT_A, 3);
            fb[0] = mk_hdr(PKT_WR, 8'd7, 8'd0, 8'd5, 32'd0); fb[1] = 64'h2000; fb[2] = 64'h1; fb[3] = 64'h0; fu[3] = 1;
            send(PORT_A, 4);
            n0 = tx_n;
            fb[0] = ctrl(OP_LOAD_END, 8'd0, 24'd0, 8'd1); fb[1] = {32'd5, 32'd0};
            send(PORT_A, 2); idle(20);
            k = find_op(n0, OP_LOAD_ACK); th = txd[k];
            chk(k >= 0 && th.arg[CTRL_ERR_BIT], "aborted weight frame -> LOAD_ACK with error flag");

            // ---- memory stops accepting mid-frame, and never goes idle ----
            fb[0] = ctrl(OP_JOB_ASSIGN, 8'd0, 24'd0, 8'd2); fb[1] = {32'd5, 32'd100}; fb[2] = {32'd2000, 32'd0};
            send(PORT_A, 3);
            #1 mem_dead = 1; weight_memory_idle = 0;
            fb[0] = mk_hdr(PKT_WR, 8'd7, 8'd0, 8'd5, 32'd0); fb[1] = 64'h3000;
            for (int i = 0; i < 4; i++) fb[2+i] = i;
            send(PORT_A, 6);                                 // completes only via the watchdog
            n0 = tx_n;
            fb[0] = ctrl(OP_LOAD_END, 8'd0, 24'd0, 8'd1); fb[1] = {32'd5, 32'd0};
            send(PORT_A, 2); idle(WATCHDOG_CYCLES + 50);
            k = find_op(n0, OP_LOAD_ACK); th = txd[k];
            chk(k >= 0 && th.arg[CTRL_ERR_BIT], "memory stuck -> frame dropped, LOAD_ACK with error flag (no hang)");
            #1 mem_dead = 0; weight_memory_idle = 1;

            // ---- core stops accepting mid-frame ----
            core_dead = 1;
            c0 = ci_n;
            fb[0] = mk_hdr(PKT_SPIKE, 8'd7, 8'd3, 8'd2, 32'd0); fb[1] = 64'h11; fb[2] = 64'h22;
            send(PORT_B, 3);                                 // completes only via the watchdog
            idle(10);
            core_dead = 0;
            fb[0] = mk_hdr(PKT_SPIKE, 8'd7, 8'd3, 8'd1, 32'd0); fb[1] = 64'h33;
            send(PORT_B, 2); idle(30);
            chk(ci_n == c0 + 3 && ciu[c0] && cil[c0] && cid[c0 + 2] == 64'h33 && !ciu[c0 + 2],
                "dead core: frame dropped, owed terminator delivered before the next frame");

            // ---- core never finishes its timestep ----
            n0 = tx_n;
            fb[0] = mk_ctrl(OP_TICK, 1'b0, 8'hFF, 8'd0, 8'd1, 24'd0); fb[1] = {32'd5, 32'd20};
            send(PORT_A, 2);
            idle(TICK_WATCHDOG_CYCLES + 50);
            k = find_op(n0, OP_DONE); th = txd[k];
            chk(k >= 0 && th.arg[CTRL_ERR_BIT] && txd[k + 1] == {32'd5, 32'd20} && !mid_timestep,
                "core hang -> DONE(t=20) with error flag, node back to idle");

            // ---- core stalls mid-frame on its output ----
            n0 = tx_n;
            core_beat(mk_hdr(PKT_SPIKE, 8'd2, 8'd7, 8'd3, 32'd0), 1'b0);
            core_beat(64'hAB, 1'b0);
            idle(WATCHDOG_CYCLES + 50);                                   // core goes quiet
            chk(tx_n == n0 + 3 && txl[n0 + 2] && txu[n0 + 2], "core stalled mid-frame -> terminator sent to the network");
            core_beat(64'hAC, 1'b0);                         // late remainder: discarded
            core_beat(64'hAD, 1'b1);
            idle(20);
            chk(tx_n == n0 + 3, "remainder of the aborted core frame discarded");
            core_beat(mk_hdr(PKT_SPIKE, 8'd2, 8'd7, 8'd1, 32'd1), 1'b0);
            core_beat(64'hAE, 1'b1);
            idle(20);
            chk(tx_n == n0 + 5 && txd[n0 + 4] == 64'hAE && !txu[n0 + 4], "next core frame goes out cleanly");

            chk(watchdog_event_count[0] > watchdog_event_count_before[0] && watchdog_event_count[1] > watchdog_event_count_before[1] && watchdog_event_count[2] > watchdog_event_count_before[2],
                "rx / tx / tick watchdog events reported");

            // ---- illegal FSM states ----
            // (tick_state is 3 bits now that TICK_RESET exists; 3'h7 is unused)
            force dut.rx_state[3:0] = 4'hF; force dut.tx_state[2:0] = 3'h7; force dut.tick_state[2:0] = 3'h7;
            idle(1);
            release dut.rx_state[3:0]; release dut.tx_state[2:0]; release dut.tick_state[2:0];
            idle(3);                                         // illegal -> <FSM>_RESET -> idle
            // idle encodings: RX_EXPECT_HEADER = TX_IDLE = TICK_IDLE = 1 (0 is the RESET state)
            chk(dut.rx_state == 1 && dut.tx_state == 1 && dut.tick_state == 1, "illegal RX/TX/tick states returned to idle (via RESET)");
            n0 = tx_n; c0 = ci_n;
            fb[0] = mk_hdr(PKT_SPIKE, 8'd7, 8'd3, 8'd1, 32'd0); fb[1] = 64'h44;
            send(PORT_B, 2);
            fb[0] = mk_ctrl(OP_TICK, 1'b0, 8'hFF, 8'd0, 8'd1, 24'd0); fb[1] = {32'd5, 32'd30};
            send(PORT_A, 2); idle(5);
            pulse_done(); idle(30);
            k = find_op(n0, OP_DONE);
            chk(ci_n == c0 + 2 && k >= 0 && txd[k + 1] == {32'd5, 32'd30}, "spikes and ticks work after the upset");

            // ---- topology change reported to the master ----
            n0 = tx_n;
            #1 link_up = 2'b11;                                 // a new FPGA appeared downstream
            idle(30);
            k = find_op(n0, OP_TOPO_CHANGE); th = txd[k];
            chk(k >= 0 && th.dst == 8'd0 && th.src == node_id, "link change -> TOPO_CHANGE sent to the master");
        end else begin
            // ======================= MASTER =======================
            chk(node_id == 0 && node_id_valid, "master is ID 0 from reset");
            idle(60);
            chk(tx_n == 0, "no enumeration while no link is up");
            #1 link_up = 2'b10;
            idle(60);
            k = find_op(0, OP_ENUM); th = txd[k];
            chk(k == 0 && th.flags[0] && th.dst == 8'd2 && th.arg[8] == SIDE_B && th.arg[7:0] == 8'd1,
                "auto enumeration, only link B up: ENUM(side B, position 1) out of link B");
            chk(downstream_port == PORT_NONE && upstream_port == PORT_NONE, "master: no up/downstream port (routes by side)");

            // ---- ENUM_DONE never comes back: retry ----
            n0 = tx_n;
            idle(ENUMERATION_WATCHDOG_CYCLES + 50);
            chk(find_op(n0, OP_ENUM) >= 0 && watchdog_event_count[3] >= 1, "ENUM_DONE lost -> enumeration retried by the watchdog");

            n0 = tx_n;
            fb[0] = mk_ctrl(OP_ENUM_DONE, 1'b0, 8'd0, NODE_PENDING, 8'd0, {15'd0, SIDE_B, 8'd3});
            send(PORT_B, 1); idle(20);
            k = find_op(n0, OP_SET_NUM); th = txd[k];
            chk(k >= 0 && th.dst == 8'hFF && th.arg[7:0] == 8'd0 && th.arg[15:8] == 8'd3,
                "ENUM_DONE(side B, 3) with link A down -> broadcast SET_NUM(A 0, B 3)");
            fb[0] = txd[k];
            send(PORT_LOCAL, 1); idle(5);
            // ENUMERATION_COMPLETE = 5 (0 is ENUMERATION_RESET)
            chk(num_nodes == 4 && enumeration_done && dut.enumeration_state == 3'd5, "master learns num_nodes=4, enumeration FSM done");

            // ---- link change re-enumerates, now both sides: A first, then B ----
            n0 = tx_n;
            #1 link_up = 2'b11;
            idle(AUTO_ENUMERATION_DELAY_CYCLES + 40);
            k = find_op(n0, OP_ENUM); th = txd[k];
            chk(k >= 0 && th.dst == 8'd1 && th.arg[8] == SIDE_A && th.arg[7:0] == 8'd1,
                "link change -> re-enumeration starts with ENUM(side A, position 1) out of link A");
            n0 = tx_n;
            fb[0] = mk_ctrl(OP_ENUM_DONE, 1'b0, 8'd0, NODE_PENDING, 8'd0, {15'd0, SIDE_A, 8'd3});
            send(PORT_A, 1); idle(20);
            k = find_op(n0, OP_ENUM); th = txd[k];
            chk(k >= 0 && th.dst == 8'd2 && th.arg[8] == SIDE_B && th.arg[7:0] == 8'd1 && find_op(n0, OP_SET_NUM) < 0,
                "ENUM_DONE(side A, 3) -> ENUM(side B, position 1) out of link B, no SET_NUM yet");
            n0 = tx_n;
            fb[0] = mk_ctrl(OP_ENUM_DONE, 1'b0, 8'd0, NODE_PENDING, 8'd0, {15'd0, SIDE_B, 8'd2});
            send(PORT_B, 1); idle(20);
            k = find_op(n0, OP_SET_NUM); th = txd[k];
            chk(k >= 0 && th.dst == 8'hFF && th.arg[7:0] == 8'd3 && th.arg[15:8] == 8'd2,
                "ENUM_DONE(side B, 2) -> broadcast SET_NUM(A 3, B 2)");
            fb[0] = txd[k];
            send(PORT_LOCAL, 1); idle(5);
            chk(num_nodes == 6 && node_id == 0 && side_a_count == 3 && side_b_count == 2 && enumeration_done,
                "master: num_nodes=6, layout A 3 / B 2, still ID 0");

            // ---- TOPO_CHANGE from a daughter re-enumerates ----
            n0 = tx_n;
            fb[0] = mk_ctrl(OP_TOPO_CHANGE, 1'b0, 8'd0, 8'd2, 8'd0, 24'd0);
            send(PORT_A, 1); idle(AUTO_ENUMERATION_DELAY_CYCLES + 40);
            chk(find_op(n0, OP_ENUM) >= 0, "TOPO_CHANGE from a daughter -> re-enumeration");
            fb[0] = mk_ctrl(OP_SET_NUM, 1'b0, 8'hFF, 8'd0, 8'd0, {8'd0, 8'd2, 8'd3});
            send(PORT_LOCAL, 1); idle(5);

            // ---- events to the barrier ----
            fb[0] = mk_ctrl(OP_LOAD_ACK, 1'b0, 8'd0, 8'd2, 8'd1, 24'd0); fb[1] = {32'd7, 32'd0};
            send(PORT_B, 2);
            fb[0] = mk_ctrl(OP_DONE, 1'b0, 8'd0, 8'd3, 8'd1, 24'd1); fb[1] = {32'd7, 32'd3};   // error flag set
            send(PORT_B, 2); idle(5);
            chk(ev_n == 2 && ev_op[0] == OP_LOAD_ACK && ev_src[0] == 2 && !ev_err[0] &&
                ev_op[1] == OP_DONE && ev_src[1] == 3 && ev_val[1] == 3 && ev_err[1] && ev_counts[1] == 0,
                "LOAD_ACK and DONE(+error flag) delivered to the barrier");
            fb[0] = mk_ctrl(OP_DONE, 1'b0, 8'd0, 8'd4, 8'd2, 24'd0); fb[1] = {32'd7, 32'd4};
            fb[2] = {16'd4, 16'd3, 16'd2, 16'd1};
            send(PORT_A, 3); idle(5);
            chk(ev_n == 3 && ev_op[2] == OP_DONE && ev_src[2] == 4 && ev_counts[2] == {16'd4, 16'd3, 16'd2, 16'd1},
                "DONE frame counts (payload beat 2) delivered to the barrier");

            // ---- TICK broadcast from the barrier ----
            n0 = tx_n;
            @(posedge clk); #1 barrier_tick_valid = 1; barrier_tick_job_id = 7; barrier_tick_timestep = 5;
            @(posedge clk); while (!barrier_tick_ready) @(posedge clk);
            #1 barrier_tick_valid = 0;
            idle(20);
            k = find_op(n0, OP_TICK); th = txd[k];
            chk(k >= 0 && th.dst == 8'hFF && txd[k + 1] == {32'd7, 32'd5}, "barrier TICK(job 7, t=5) broadcast");

            // ---- host stream in / out ----
            n0 = tx_n;
            for (int b = 0; b < 4; b++) begin
                @(posedge clk); #1;
                host_in_tdata = (b == 0) ? mk_hdr(PKT_WR, 8'd2, 8'd0, 8'd3, 0) : 64'hF00 + b;
                host_in_tlast = (b == 3); host_in_tvalid = 1;
                @(posedge clk); while (!host_in_tready) @(posedge clk);
                #1 host_in_tvalid = 0;
            end
            idle(20);
            chk(tx_n == n0 + 4 && txd[n0][63:60] == PKT_WR && txd[n0 + 3] == 64'hF03 && txl[n0 + 3],
                "host DMA frame forwarded to the network");
            fb[0] = mk_hdr(PKT_OUT, 8'd0, 8'd3, 8'd1, 32'd0); fb[1] = 64'h0123;
            send(PORT_B, 2); idle(20);
            chk(ho_n == 2 && hod[1] == 64'h0123, "PKT_OUT frame delivered to the host stream");
            chk(host_out_frames == 0, "an uncounted PKT_OUT frame does not pulse host_out_frame_pulse");
            fb[0] = mk_hdr(PKT_OUT, 8'd0, 8'd3, 8'd1, 32'd0) | (64'd1 << (56 + FLAG_COUNTED)); fb[1] = 64'h0456;
            send(PORT_B, 2); idle(20);
            chk(ho_n == 4 && host_out_frames == 1, "a counted PKT_OUT frame delivered to the host pulses host_out_frame_pulse");
            fb[0] = mk_hdr(PKT_OUT, 8'd0, 8'd3, 8'd1, 32'd0) | (64'd1 << (56 + FLAG_COUNTED)); fb[1] = 64'h0789; fu[1] = 1;
            send(PORT_B, 2); idle(20);
            fu[1] = 0;
            chk(host_out_frames == 1, "an aborted (tuser) PKT_OUT frame is not counted as delivered");
            // host DMA spike frame: FLAG_COUNTED is cleared on the way out
            n0 = tx_n;
            for (int b = 0; b < 2; b++) begin
                @(posedge clk); #1;
                host_in_tdata = (b == 0) ? (mk_hdr(PKT_SPIKE, 8'd2, 8'd0, 8'd1, 0) | (64'd1 << (56 + FLAG_COUNTED))) : 64'h8000_0001;
                host_in_tlast = (b == 1); host_in_tvalid = 1;
                @(posedge clk); while (!host_in_tready) @(posedge clk);
                #1 host_in_tvalid = 0;
            end
            idle(20);
            chk(tx_n == n0 + 2 && txd[n0][63:60] == PKT_SPIKE && !txd[n0][56 + FLAG_COUNTED] && txd[n0 + 1] == 64'h8000_0001,
                "host DMA spike frame leaves with FLAG_COUNTED cleared (host input is never counted)");

            // ---- illegal enumeration state ----
            n0 = tx_n;
            force dut.enumeration_state[2:0] = 3'h7;
            idle(1);
            release dut.enumeration_state[2:0];
            idle(AUTO_ENUMERATION_DELAY_CYCLES + 40);
            chk(find_op(n0, OP_ENUM) >= 0, "illegal enumeration state -> recovers and re-enumerates");
        end

        o_finished = 1;
    end
endmodule

module tb_snn_node_controller;
    logic fd, fm;
    int   ed, em;
    node_controller_test_harness #(.IS_MASTER(1'b0)) h_daughter (.o_finished(fd), .o_fails(ed));
    node_controller_test_harness #(.IS_MASTER(1'b1)) h_master   (.o_finished(fm), .o_fails(em));
    initial begin
        fork
            wait (fd && fm);
            #3_000_000;
        join_any
        if (fd && fm && ed == 0 && em == 0) $display("TEST PASSED: tb_snn_node_controller");
        else $display("TEST FAILED: tb_snn_node_controller (daughter %0d, master %0d failures, finished %b%b)", ed, em, fd, fm);
        $finish;
    end
endmodule
