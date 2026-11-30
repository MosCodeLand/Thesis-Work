// ---------------------------------------------------------------------------
// tb_snn_waterfall_allocator
//  Directed: the waterfall scenario from the spec (5 FPGAs x 25 neurons,
//            100-neuron job -> FPGAs 0-3, next job -> FPGA 4, release, reuse
//            from the lowest ID), the 70% weight-memory limit, absent nodes,
//            all-or-nothing failure, zero-size jobs.
//  Random:   300 random allocate/release operations checked beat-for-beat
//            against a reference model, with random backpressure on assignment_*.
//  Faults:   the assignment consumer dies after taking one assignment ->
//            watchdog aborts, every claim of that job is rolled back (the
//            table must match the model as if the request never happened);
//            illegal FSM state -> idle, next allocation matches the model.
// ---------------------------------------------------------------------------
`timescale 1ns/1ps
module tb_snn_waterfall_allocator import snn_pkg::*;;
    localparam int MAXN             = 8;
    localparam int NODE_INDEX_WIDTH = 3;

    logic clk = 0, rst = 1;
    always #5 clk = ~clk;

    logic                        idle;
    logic                        table_write_enable = 0;
    logic [NODE_INDEX_WIDTH-1:0] table_write_addr = 0;
    node_table_entry_t           table_write_data;
    logic [7:0]                  num_nodes = 0;
    logic                        request_valid = 0, request_ready;
    logic [31:0]                 request_job = 0, request_neurons = 0, request_fan_in = 0;
    logic                        assignment_valid, assignment_ready = 0, assignment_last;
    logic [7:0]                  assignment_node;
    logic [31:0]                 assignment_first_neuron, assignment_neuron_count;
    logic                        done_pulse, success, watchdog_abort, watchdog_event_pulse;
    logic [31:0]                 capacity_available;
    logic [7:0]                  nodes_used;
    logic                        release_valid = 0, release_ready, release_done_pulse;
    logic [31:0]                 release_job = 0;

    snn_waterfall_allocator #(.MAX_NODES(MAXN), .NODE_INDEX_WIDTH(NODE_INDEX_WIDTH), .WATCHDOG_CYCLES(300)) dut (
        .i_clk                     (clk),
        .i_rst                     (rst),
        .o_idle                    (idle),
        .i_table_write_enable      (table_write_enable),
        .i_table_write_addr        (table_write_addr),
        .i_table_write_data        (table_write_data),
        .i_num_nodes               (num_nodes),
        .i_request_valid           (request_valid),
        .o_request_ready           (request_ready),
        .i_request_job             (request_job),
        .i_request_neurons         (request_neurons),
        .i_request_fan_in          (request_fan_in),
        .o_assignment_valid        (assignment_valid),
        .i_assignment_ready        (assignment_ready),
        .o_assignment_node         (assignment_node),
        .o_assignment_first_neuron (assignment_first_neuron),
        .o_assignment_neuron_count (assignment_neuron_count),
        .o_assignment_last         (assignment_last),
        .o_done_pulse              (done_pulse),
        .o_success                 (success),
        .o_watchdog_abort          (watchdog_abort),
        .o_capacity_available      (capacity_available),
        .o_nodes_used              (nodes_used),
        .i_release_valid           (release_valid),
        .o_release_ready           (release_ready),
        .i_release_job             (release_job),
        .o_release_done_pulse      (release_done_pulse),
        .o_watchdog_event_pulse    (watchdog_event_pulse)
    );

    // ---------------- reference model ----------------
    logic        m_present [MAXN];
    logic [31:0] m_job [MAXN], m_nfree [MAXN], m_scap [MAXN], m_sused [MAXN];
    logic [7:0]  m_thr [MAXN];
    logic [31:0] m_an [MAXN], m_as [MAXN];

    function automatic logic [31:0] m_cap(input int k, input logic [31:0] fanin);
        logic [63:0] budget, used100, q;
        if (fanin == 0) return m_nfree[k];
        budget  = 64'(m_scap[k]) * 64'(m_thr[k]);
        used100 = 64'(m_sused[k]) * 64'd100;
        q = (budget > used100) ? (budget - used100) / (64'(fanin) * 64'd100) : 64'd0;
        if (q > 64'(m_nfree[k])) return m_nfree[k];
        return q[31:0];
    endfunction

    // expected result of a request (does not modify the model)
    int          e_cnt;
    logic        e_ok;
    logic [31:0] e_cap;
    logic [7:0]  e_node [MAXN];
    logic [31:0] e_first [MAXN], e_count [MAXN];

    task automatic m_alloc(input logic [31:0] n, input logic [31:0] fanin);
        logic [31:0] rem, c, t, first;
        rem = n; e_cap = 0; e_cnt = 0; first = 0;
        for (int k = 0; k < num_nodes && k < MAXN && rem != 0; k++) begin
            if (m_present[k] && m_job[k] == 0) begin
                c = m_cap(k, fanin);
                t = (c < rem) ? c : rem;
                if (t != 0) begin
                    e_node[e_cnt] = k; e_first[e_cnt] = first; e_count[e_cnt] = t;
                    e_cnt++; first += t; rem -= t; e_cap += t;
                end
            end
        end
        e_ok = (rem == 0);
        if (!e_ok) e_cnt = 0;
    endtask

    task automatic m_commit(input logic [31:0] job, input logic [31:0] fanin);
        for (int j = 0; j < e_cnt; j++) begin
            m_job[e_node[j]]    = job;
            m_nfree[e_node[j]] -= e_count[j];
            m_sused[e_node[j]] += e_count[j] * fanin;
            m_an[e_node[j]]     = e_count[j];
            m_as[e_node[j]]     = e_count[j] * fanin;
        end
    endtask

    task automatic m_release(input logic [31:0] job);
        for (int k = 0; k < MAXN; k++)
            if (job != 0 && m_job[k] == job) begin
                m_job[k] = 0; m_nfree[k] += m_an[k]; m_sused[k] -= m_as[k]; m_an[k] = 0; m_as[k] = 0;
            end
    endtask

    // ---------------- DUT drivers ----------------
    task automatic set_node(input int k, input logic present, input logic [31:0] nfree,
                            input logic [31:0] scap, input logic [31:0] sused, input logic [7:0] thr);
        @(posedge clk); #1;
        table_write_enable = 1; table_write_addr = k;
        table_write_data.present = present; table_write_data.job = 0; table_write_data.neurons_free = nfree;
        table_write_data.synapse_capacity = scap; table_write_data.synapses_used = sused; table_write_data.fill_threshold_percent = thr;
        @(posedge clk); #1 table_write_enable = 0;
        m_present[k] = present; m_job[k] = 0; m_nfree[k] = nfree; m_scap[k] = scap;
        m_sused[k] = sused; m_thr[k] = thr; m_an[k] = 0; m_as[k] = 0;
    endtask

    integer      seed = 99;
    int          rdy_pct = 100;
    int          stall_after = 1000;      // consumer dies after this many assignments
    logic        g_wdog;
    int          g_cnt;
    logic        g_ok;
    logic [31:0] g_cap;
    logic [7:0]  g_node [MAXN];
    logic [31:0] g_first [MAXN], g_count [MAXN];
    logic        g_last [MAXN];

    task automatic dut_alloc(input logic [31:0] job, input logic [31:0] n, input logic [31:0] fanin);
        bit fin;
        @(posedge clk); #1;
        request_valid = 1; request_job = job; request_neurons = n; request_fan_in = fanin;
        @(posedge clk);
        while (!request_ready) @(posedge clk);
        #1 request_valid = 0;
        g_cnt = 0; fin = 0;
        while (!fin) begin
            assignment_ready = (g_cnt < stall_after) && (({$random(seed)} % 100) < rdy_pct);
            @(posedge clk);
            if (assignment_valid && assignment_ready) begin
                if (g_cnt < MAXN) begin
                    g_node[g_cnt] = assignment_node; g_first[g_cnt] = assignment_first_neuron;
                    g_count[g_cnt] = assignment_neuron_count; g_last[g_cnt] = assignment_last;
                end
                g_cnt++;
            end
            if (done_pulse) begin fin = 1; g_ok = success; g_cap = capacity_available; g_wdog = watchdog_abort; end
            #1;
        end
        assignment_ready = 0;
    endtask

    task automatic dut_release(input logic [31:0] job);
        @(posedge clk); #1;
        release_valid = 1; release_job = job;
        @(posedge clk);
        while (!release_ready) @(posedge clk);
        #1 release_valid = 0;
        while (!release_done_pulse) @(posedge clk);
    endtask

    int fails = 0, checks = 0;

    // run one request on both DUT and model and compare
    task automatic do_alloc(input logic [31:0] job, input logic [31:0] n,
                            input logic [31:0] fanin, input string tag, input bit verbose = 0);
        bit bad;
        m_alloc(n, fanin);
        dut_alloc(job, n, fanin);
        bad = 0;
        if (g_ok !== e_ok) bad = 1;
        if (g_cnt != e_cnt) bad = 1;
        if (e_ok && g_cap !== e_cap) bad = 1;
        if (!e_ok && g_cap !== e_cap) bad = 1;
        for (int j = 0; j < e_cnt && j < g_cnt; j++) begin
            if (g_node[j] !== e_node[j] || g_first[j] !== e_first[j] ||
                g_count[j] !== e_count[j] || g_last[j] !== (j == e_cnt - 1)) bad = 1;
        end
        checks++;
        if (bad) begin
            fails++;
            $display("FAIL [%s] job %0d n=%0d fanin=%0d: dut ok=%0d cnt=%0d cap=%0d | model ok=%0d cnt=%0d cap=%0d",
                     tag, job, n, fanin, g_ok, g_cnt, g_cap, e_ok, e_cnt, e_cap);
            for (int j = 0; j < g_cnt && j < MAXN; j++)
                $display("      dut   node %0d first %0d count %0d last %0d", g_node[j], g_first[j], g_count[j], g_last[j]);
            for (int j = 0; j < e_cnt; j++)
                $display("      model node %0d first %0d count %0d", e_node[j], e_first[j], e_count[j]);
        end else if (verbose) begin
            if (e_ok) $display("ok   [%s] job %0d, %0d neurons -> placed", tag, job, n);
            else      $display("ok   [%s] job %0d, %0d neurons -> REJECTED (does not fit)", tag, job, n);
            for (int j = 0; j < g_cnt; j++)
                $display("        FPGA %0d gets neurons %0d..%0d", g_node[j], g_first[j], g_first[j] + g_count[j] - 1);
            if (!e_ok) $display("        capacity available was %0d", g_cap);
        end
        if (e_ok) m_commit(job, fanin);
    endtask

    task automatic do_release(input logic [31:0] job);
        m_release(job);
        dut_release(job);
    endtask

    // active job list for random test
    logic [31:0] active [64];
    int          n_active;
    logic [31:0] next_job;

    initial begin
        for (int k = 0; k < MAXN; k++) begin
            m_present[k] = 0; m_job[k] = 0; m_nfree[k] = 0; m_scap[k] = 0;
            m_sused[k] = 0; m_thr[k] = 70; m_an[k] = 0; m_as[k] = 0;
        end
        table_write_data = '0;
        repeat (3) @(posedge clk);
        #1 rst = 0;

        // ===== directed: the spec's waterfall example =====
        $display("--- 5 FPGAs x 25 neurons, no memory limit ---");
        num_nodes = 5;
        for (int k = 0; k < 5; k++) set_node(k, 1, 25, 1000000, 0, 70);
        do_alloc(1, 100, 0, "job1 needs 100", 1);
        do_alloc(2, 25,  0, "job2 needs 25",  1);
        do_alloc(3, 10,  0, "job3 all busy",  1);
        do_release(1);
        $display("        (job1 released)");
        do_alloc(3, 30,  0, "job3 after release", 1);
        do_alloc(4, 0,   0, "zero-size job", 1);

        // ===== directed: 70% weight memory limit =====
        $display("--- weight memory limit: 1000 weights, 70%%, fan-in 10 -> 70 neurons/FPGA ---");
        num_nodes = 3;
        for (int k = 0; k < 3; k++) set_node(k, 1, 100, 1000, 0, 70);
        do_alloc(10, 100, 10, "mem-limited 100", 1);
        do_release(10);
        set_node(0, 1, 100, 1000, 200, 70);   // 200 weights already resident
        do_alloc(11, 100, 10, "partially full FPGA0", 1);
        do_release(11);
        set_node(1, 0, 100, 1000, 0, 70);     // FPGA1 absent / link down
        do_alloc(12, 100, 10, "FPGA1 absent", 1);
        do_alloc(13, 500, 10, "too big", 1);

        // ===== random vs model =====
        $display("--- 300 random operations vs reference model ---");
        num_nodes = MAXN;
        for (int k = 0; k < MAXN; k++)
            set_node(k, ({$random(seed)} % 8) != 0, {$random(seed)} % 60,
                     {$random(seed)} % 5000, {$random(seed)} % 800, 8'(50 + {$random(seed)} % 51));
        n_active = 0; next_job = 100;
        for (int op = 0; op < 300; op++) begin
            rdy_pct = 30 + {$random(seed)} % 71;
            if (n_active > 0 && ({$random(seed)} % 3) == 0) begin
                int j;
                j = {$random(seed)} % n_active;
                do_release(active[j]);
                active[j] = active[n_active - 1];
                n_active--;
            end else begin
                do_alloc(next_job, {$random(seed)} % 150, {$random(seed)} % 21, "random");
                if (g_ok && n_active < 64) begin active[n_active] = next_job; n_active++; end
                next_job++;
            end
        end

        // ===== faults =====
        $display("--- faults ---");
        for (int a = 0; a < n_active; a++) do_release(active[a]);
        n_active = 0;
        num_nodes = 4;
        for (int k = 0; k < 4; k++) set_node(k, 1, 25, 1000000, 0, 70);
        rdy_pct = 100;

        // consumer takes the first assignment (FPGA 0 claimed), then dies
        stall_after = 1;
        dut_alloc(900, 60, 0);
        stall_after = 1000;
        checks++;
        if (g_ok || !g_wdog) begin
            fails++; $display("FAIL watchdog did not abort the stuck allocation (ok=%0d wdog=%0d)", g_ok, g_wdog);
        end else $display("ok   consumer died mid-placement -> watchdog abort (ok=0, wdog=1)");
        // the model never committed job 900: the DUT must agree (rolled back)
        do_alloc(901, 100, 0, "after rollback", 1);

        // illegal FSM state
        do_release(901);
        force dut.allocator_state[2:0] = 3'h7;
        @(posedge clk); #1 release dut.allocator_state[2:0];
        repeat (3) @(posedge clk);
        checks++;
        // allocator_state encoding: 0 = ALLOC_RESET, 1 = ALLOC_IDLE (illegal -> RESET -> IDLE)
        if (dut.allocator_state != 1) begin fails++; $display("FAIL allocator did not return to idle"); end
        else $display("ok   illegal allocator state returned to idle");
        do_alloc(902, 40, 0, "after upset", 1);

        if (fails == 0) $display("TEST PASSED: tb_snn_waterfall_allocator (%0d allocation checks)", checks);
        else            $display("TEST FAILED: tb_snn_waterfall_allocator (%0d of %0d checks failed)", fails, checks);
        $finish;
    end

    initial begin #20_000_000; $display("TEST FAILED: tb_snn_waterfall_allocator timeout"); $finish; end
endmodule
