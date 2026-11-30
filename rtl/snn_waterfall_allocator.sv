// ---------------------------------------------------------------------------
// snn_waterfall_allocator - waterfall placement of a job's neurons across FPGAs
// ---------------------------------------------------------------------------
//! Waterfall neuron allocator (reference implementation; on the XCZU3EG
//! master the same policy can run on the A53).
//!
//! Policy:
//! - Walk the nodes from the lowest ID upwards, skipping absent or busy nodes.
//! - Each usable node takes as many of the remaining neurons as it can hold:
//!   capacity = min(neurons_free,
//!                  (synapse_capacity * fill_threshold_percent - synapses_used * 100)
//!                  / (fan_in * 100))       (fan_in 0 = no weight limit)
//! - Neurons are split contiguously; a used node becomes busy (whole-node
//!   ownership). All-or-nothing: a dry-run pass first checks the job fits,
//!   then a commit pass emits one assignment beat per node and claims it.
//!
//! Interfaces: node table write port (use while idle), allocation request,
//! assignment stream (valid/ready), completion pulse, job release.
//!
//! FSM (allocator_state):
//! - ALLOC_RESET (job context, scan, divider start and output registers
//!   cleared; held while rst is high) -> ALLOC_IDLE
//! - ALLOC_IDLE --request--> ALLOC_EVALUATE_NODE <-> ALLOC_WAIT_DIVIDER
//!   -> ALLOC_TAKE_NEURONS -> (commit pass) ALLOC_EMIT_ASSIGNMENT -> ALLOC_EVALUATE_NODE
//! - ALLOC_IDLE --release--> ALLOC_RELEASE_SCAN (one node per cycle) -> ALLOC_IDLE
//! - any illegal encoding -> ALLOC_RESET
//!
//! FSM (table_state): TABLE_RESET (node table cleared; held while rst is
//! high) -> TABLE_RUN. The node table is configuration written by software,
//! so it has its own reset FSM: an allocator FSM upset (illegal state ->
//! ALLOC_RESET) does not erase it.
//!
//! Watchdog: ALLOC_WAIT_DIVIDER (divider never answers) and
//! ALLOC_EMIT_ASSIGNMENT (assignment consumer never takes the beat) are
//! watched. On expiry the allocator ROLLS BACK every node it already claimed
//! for this job (via ALLOC_RELEASE_SCAN), then reports done_pulse with
//! success = 0 and watchdog_abort = 1. It never leaves a job half-placed.
`timescale 1ns/1ps
module snn_waterfall_allocator import snn_pkg::*; #(
    parameter int MAX_NODES        = 16,                                     //! node table size
    parameter int NODE_INDEX_WIDTH = (MAX_NODES > 1) ? $clog2(MAX_NODES) : 1, //! width of a node table index
    parameter int WATCHDOG_CYCLES  = 100000                                  //! cycles without progress before a wait is aborted
)(
    // ---------------- I/O ----------------
    input  logic                        i_clk,                       //! system clock
    input  logic                        i_rst,                       //! synchronous reset, active high
    output logic                        o_idle,                      //! 1 = FSM idle (table may be written)

    // node table write port (use while idle)
    input  logic                        i_table_write_enable,        //! write table_write_data into the node table
    input  logic [NODE_INDEX_WIDTH-1:0] i_table_write_addr,          //! node table row to write
    input  node_table_entry_t           i_table_write_data,          //! new node table row (allocation bookkeeping is cleared)
    input  logic [7:0]                  i_num_nodes,                 //! nodes in the system (clamped to MAX_NODES)

    // allocation request
    input  logic                        i_request_valid,             //! allocation request valid
    output logic                        o_request_ready,             //! request accepted (idle and no release pending)
    input  logic [31:0]                 i_request_job,               //! job ID to place, non-zero
    input  logic [31:0]                 i_request_neurons,           //! number of neurons to place
    input  logic [31:0]                 i_request_fan_in,            //! weights per neuron (0 = no weight limit)

    // assignment stream, one beat per node used
    output logic                        o_assignment_valid,          //! assignment beat valid
    input  logic                        i_assignment_ready,          //! consumer takes the assignment beat
    output logic [7:0]                  o_assignment_node,           //! node ID receiving neurons
    output logic [31:0]                 o_assignment_first_neuron,   //! first neuron index placed on that node
    output logic [31:0]                 o_assignment_neuron_count,   //! number of neurons placed on that node
    output logic                        o_assignment_last,           //! last assignment beat of the job

    // completion of a request
    output logic                        o_done_pulse,                //! 1-cycle pulse: request finished
    output logic                        o_success,                   //! with done_pulse: 1 = job placed
    output logic                        o_watchdog_abort,            //! with done_pulse: 1 = aborted by the watchdog (rolled back)
    output logic [31:0]                 o_capacity_available,        //! with done_pulse: neurons that could be placed (dry run)
    output logic [7:0]                  o_nodes_used,                //! nodes used by the last placed job

    // release a finished job
    input  logic                        i_release_valid,             //! release request valid (priority over allocation)
    output logic                        o_release_ready,             //! release accepted (idle)
    input  logic [31:0]                 i_release_job,               //! job ID to release
    output logic                        o_release_done_pulse,        //! 1-cycle pulse: release finished

    output logic                        o_watchdog_event_pulse       //! 1-cycle pulse to the node watchdog supervisor
);
    // ---------------- Signals ----------------
    typedef enum logic [2:0] {
        ALLOC_RESET,                                   //! reset: registers cleared, held while rst is high
        ALLOC_IDLE,                                    //! waiting for a request or a release
        ALLOC_EVALUATE_NODE,                           //! check the scanned node / end of scan
        ALLOC_WAIT_DIVIDER,                            //! waiting for the weight-limit division
        ALLOC_TAKE_NEURONS,                            //! take min(capacity, remaining) on this node
        ALLOC_EMIT_ASSIGNMENT,                         //! commit pass: assignment beat waits for ready
        ALLOC_RELEASE_SCAN                             //! free every node of a job (release or rollback)
    } allocator_state_e;                               //! allocator FSM states
    (* fsm_safe_state = "reset_state" *)
    allocator_state_e allocator_state = ALLOC_RESET;   //! current state
    allocator_state_e allocator_next_state;            //! next state (combinational)
    logic             allocator_in_reset;              //! allocator FSM is in ALLOC_RESET

    typedef enum logic {TABLE_RESET, TABLE_RUN} table_state_e;   //! node table FSM states
    (* fsm_safe_state = "reset_state" *)
    table_state_e     table_state = TABLE_RESET;       //! node table FSM current state
    table_state_e     table_next_state;                //! node table FSM next state (combinational)
    logic             table_in_reset;                  //! node table FSM is in TABLE_RESET

    // node table, one array per field
    logic        node_present                [MAX_NODES]; //! node enumerated, links up, enabled
    logic [31:0] node_job                    [MAX_NODES]; //! owning job, 0 = free
    logic [31:0] node_neurons_free           [MAX_NODES]; //! neuron slots free
    logic [31:0] node_synapse_capacity       [MAX_NODES]; //! weight capacity (entries)
    logic [31:0] node_synapses_used          [MAX_NODES]; //! weights already resident
    logic [7:0]  node_fill_threshold_percent [MAX_NODES]; //! fill threshold in percent
    logic [31:0] node_allocated_neurons      [MAX_NODES]; //! neurons claimed by the owning job (undone on release)
    logic [31:0] node_allocated_synapses     [MAX_NODES]; //! weights claimed by the owning job (undone on release)

    // job being placed / released
    logic [31:0] active_job;                           //! job ID being placed or released
    logic [31:0] job_fan_in;                           //! weights per neuron of the job being placed
    logic [31:0] job_neurons;                          //! total neurons of the job being placed
    logic        commit_pass;                          //! 0 = dry-run pass, 1 = commit pass
    logic        rollback_active;                      //! the release scan undoes a watchdog-aborted job

    // node scan
    logic [NODE_INDEX_WIDTH:0]   scan_index;           //! node being scanned (one extra bit for the end of the table)
    logic [NODE_INDEX_WIDTH-1:0] node_index;           //! scan_index as a table index
    logic [8:0]                  node_limit;           //! nodes to scan: min(num_nodes, MAX_NODES)
    logic [31:0] neurons_remaining;                    //! neurons not yet placed in this pass
    logic [31:0] next_first_neuron;                    //! first neuron index of the next assignment
    logic [31:0] node_neuron_capacity;                 //! neurons the scanned node can take
    logic [31:0] capacity_sum;                         //! neurons the dry run could place in total
    logic [31:0] neurons_to_take;                      //! min(node_neuron_capacity, neurons_remaining)

    // scanned node, read from the table
    logic        current_node_present;                 //! node_present of the scanned node
    logic [31:0] current_node_job;                     //! node_job of the scanned node
    logic [31:0] current_node_neurons_free;            //! node_neurons_free of the scanned node
    logic [31:0] current_node_synapses_used;           //! node_synapses_used of the scanned node
    logic [31:0] current_node_allocated_neurons;       //! node_allocated_neurons of the scanned node
    logic [31:0] current_node_allocated_synapses;      //! node_allocated_synapses of the scanned node

    // weight-limit division
    logic [47:0] synapse_budget_x100;                  //! synapse_capacity * fill_threshold_percent
    logic [47:0] synapses_used_x100;                   //! synapses_used * 100
    logic [47:0] divider_dividend;                     //! weight budget left (x100), 0 if over budget
    logic [47:0] divider_divisor;                      //! fan_in * 100
    logic [47:0] divider_quotient;                     //! neurons the weight budget allows
    logic        divider_busy;                         //! divider running (unused)
    logic        divider_done_pulse;                   //! divider result valid
    logic        divider_start;                        //! start the division (registered pulse)
    logic [31:0] quotient_saturated;                   //! divider_quotient clamped to 32 bits

    // watchdog
    logic        watchdog_expired_pulse;               //! a watched wait timed out: roll back

    // FSM events (one per transition / action)
    logic        start_release;                        //! idle and release requested
    logic        start_request;                        //! idle, no release, and allocation requested
    logic        scan_finished;                        //! evaluate: all neurons placed or end of the node list
    logic        dry_run_fits;                         //! dry run finished and the job fits: start the commit pass
    logic        request_rejected;                     //! dry run finished and the job does not fit
    logic        request_placed;                       //! commit pass finished
    logic        node_usable;                          //! scanned node is present and free
    logic        skip_node;                            //! evaluate: node absent or busy, go to the next
    logic        capacity_without_limit;               //! evaluate: usable node, fan_in 0 (no weight limit)
    logic        capacity_needs_divide;                //! evaluate: usable node, start the weight-limit division
    logic        divider_result;                       //! divider answered in ALLOC_WAIT_DIVIDER
    logic        take_nothing;                         //! take: node can take no neurons, go to the next
    logic        take_dry_run;                         //! take: dry run, count the neurons
    logic        take_emit;                            //! take: commit pass, emit an assignment beat
    logic        assignment_accepted;                  //! the consumer took the assignment beat
    logic        release_scan_finished;                //! release scan passed the end of the table
    logic        release_scan_step;                    //! release scan visits one node
    logic        release_node_match;                   //! the visited node belongs to the released job
    logic        state_illegal;                        //! state register holds an illegal encoding

    // output registers
    logic        assignment_valid_reg;                 //! output register for assignment_valid
    logic [7:0]  assignment_node_reg;                  //! output register for assignment_node
    logic [31:0] assignment_first_neuron_reg;          //! output register for assignment_first_neuron
    logic [31:0] assignment_neuron_count_reg;          //! output register for assignment_neuron_count
    logic        assignment_last_reg;                  //! output register for assignment_last
    logic        done_pulse_reg;                       //! output register for done_pulse
    logic        success_reg;                          //! output register for success
    logic        watchdog_abort_reg;                   //! output register for watchdog_abort
    logic [31:0] capacity_available_reg;               //! output register for capacity_available
    logic [7:0]  nodes_used_reg;                       //! output register for nodes_used
    logic        release_done_pulse_reg;               //! output register for release_done_pulse

    // ---------------- Assigns ----------------
    assign allocator_in_reset = (allocator_state == ALLOC_RESET);
    assign table_in_reset     = (table_state == TABLE_RESET);

    assign node_limit = (i_num_nodes > MAX_NODES) ? 9'(MAX_NODES) : 9'(i_num_nodes);
    assign node_index = scan_index[NODE_INDEX_WIDTH-1:0];

    assign current_node_present            = node_present[node_index];
    assign current_node_job                = node_job[node_index];
    assign current_node_neurons_free       = node_neurons_free[node_index];
    assign current_node_synapses_used      = node_synapses_used[node_index];
    assign current_node_allocated_neurons  = node_allocated_neurons[node_index];
    assign current_node_allocated_synapses = node_allocated_synapses[node_index];

    assign synapse_budget_x100 = 48'(node_synapse_capacity[node_index]) * 48'(node_fill_threshold_percent[node_index]);
    assign synapses_used_x100  = 48'(current_node_synapses_used) * 48'd100;
    assign divider_dividend    = (synapse_budget_x100 > synapses_used_x100) ? (synapse_budget_x100 - synapses_used_x100) : 48'd0;
    assign divider_divisor     = 48'(job_fan_in) * 48'd100;
    assign quotient_saturated  = (|divider_quotient[47:32]) ? 32'hFFFF_FFFF : divider_quotient[31:0];
    assign neurons_to_take     = (node_neuron_capacity < neurons_remaining) ? node_neuron_capacity : neurons_remaining;

    assign start_release          = (allocator_state == ALLOC_IDLE) && i_release_valid;
    assign start_request          = (allocator_state == ALLOC_IDLE) && !i_release_valid && i_request_valid;
    assign scan_finished          = (allocator_state == ALLOC_EVALUATE_NODE) &&
                                    (neurons_remaining == '0 || scan_index >= node_limit);
    assign dry_run_fits           = scan_finished && !commit_pass && (neurons_remaining == '0);
    assign request_rejected       = scan_finished && !commit_pass && (neurons_remaining != '0);
    assign request_placed         = scan_finished && commit_pass;
    assign node_usable            = current_node_present && (current_node_job == '0);
    assign skip_node              = (allocator_state == ALLOC_EVALUATE_NODE) && !scan_finished && !node_usable;
    assign capacity_without_limit = (allocator_state == ALLOC_EVALUATE_NODE) && !scan_finished && node_usable &&
                                    (job_fan_in == '0);
    assign capacity_needs_divide  = (allocator_state == ALLOC_EVALUATE_NODE) && !scan_finished && node_usable &&
                                    (job_fan_in != '0);
    assign divider_result         = (allocator_state == ALLOC_WAIT_DIVIDER) && divider_done_pulse;
    assign take_nothing           = (allocator_state == ALLOC_TAKE_NEURONS) && (neurons_to_take == '0);
    assign take_dry_run           = (allocator_state == ALLOC_TAKE_NEURONS) && (neurons_to_take != '0) && !commit_pass;
    assign take_emit              = (allocator_state == ALLOC_TAKE_NEURONS) && (neurons_to_take != '0) && commit_pass;
    assign assignment_accepted    = (allocator_state == ALLOC_EMIT_ASSIGNMENT) && i_assignment_ready;
    assign release_scan_finished  = (allocator_state == ALLOC_RELEASE_SCAN) && (scan_index >= MAX_NODES);
    assign release_scan_step      = (allocator_state == ALLOC_RELEASE_SCAN) && (scan_index < MAX_NODES);
    assign release_node_match     = release_scan_step && (active_job != '0) && (current_node_job == active_job);
    assign state_illegal          = (allocator_state > ALLOC_RELEASE_SCAN);

    // ---------------- Divider and watchdog ----------------
    snn_unsigned_divider #(.DATA_WIDTH(48)) u_capacity_divider (
        .i_clk        (i_clk),
        .i_rst        (i_rst),
        .i_start      (divider_start),
        .i_dividend   (divider_dividend),
        .i_divisor    (divider_divisor),
        .o_busy       (divider_busy),
        .o_done_pulse (divider_done_pulse),
        .o_quotient   (divider_quotient)
    );

    snn_progress_watchdog #(.COUNT_WIDTH(32)) u_allocator_watchdog (
        .i_clk           (i_clk),
        .i_rst           (i_rst),
        .i_limit_cycles  (32'(WATCHDOG_CYCLES)),
        .i_arm           ((allocator_state == ALLOC_WAIT_DIVIDER) || (allocator_state == ALLOC_EMIT_ASSIGNMENT)),
        .i_progress      (divider_done_pulse || (assignment_valid_reg && i_assignment_ready)),
        .o_expired_pulse (watchdog_expired_pulse)
    );

    // ---------------- FSM: allocator ----------------
    //! Next-state logic: stay by default; reset has priority, then the transitions; a watchdog expiry overrides them (rollback)
    always_comb begin : allocator_next_state_logic
        allocator_next_state = allocator_state;
        if (i_rst) allocator_next_state = ALLOC_RESET;
        else begin
            case (allocator_state)
                ALLOC_RESET:                                      allocator_next_state = ALLOC_IDLE;    // leave reset once rst is low
                ALLOC_IDLE: begin
                    if (i_release_valid)      allocator_next_state = ALLOC_RELEASE_SCAN;
                    else if (i_request_valid) allocator_next_state = ALLOC_EVALUATE_NODE;
                end
                ALLOC_EVALUATE_NODE: begin
                    if (request_rejected || request_placed) allocator_next_state = ALLOC_IDLE;
                    else if (capacity_without_limit)        allocator_next_state = ALLOC_TAKE_NEURONS;
                    else if (capacity_needs_divide)         allocator_next_state = ALLOC_WAIT_DIVIDER;
                    // dry_run_fits / skip_node: stay, evaluate the next node
                end
                ALLOC_WAIT_DIVIDER: if (divider_done_pulse) allocator_next_state = ALLOC_TAKE_NEURONS;
                ALLOC_TAKE_NEURONS: begin
                    if (take_emit) allocator_next_state = ALLOC_EMIT_ASSIGNMENT;
                    else           allocator_next_state = ALLOC_EVALUATE_NODE;
                end
                ALLOC_EMIT_ASSIGNMENT: if (i_assignment_ready)      allocator_next_state = ALLOC_EVALUATE_NODE;
                ALLOC_RELEASE_SCAN:    if (release_scan_finished) allocator_next_state = ALLOC_IDLE;
                default:                                          allocator_next_state = ALLOC_RESET;   // self-healing
            endcase
            if (watchdog_expired_pulse && !allocator_in_reset) allocator_next_state = ALLOC_RELEASE_SCAN;   // abort: roll back the claims
        end
    end

    //! State register
    always_ff @(posedge i_clk) begin : allocator_state_register
        allocator_state <= allocator_next_state;
    end

    // ---------------- FSM: node table ----------------
    //! Next-state logic: reset has priority, then TABLE_RESET -> TABLE_RUN
    always_comb begin : table_next_state_logic
        table_next_state = table_state;
        if (i_rst) table_next_state = TABLE_RESET;
        else case (table_state)
            TABLE_RESET: table_next_state = TABLE_RUN;     // leave reset once rst is low
            TABLE_RUN:   table_next_state = TABLE_RUN;
            default:     table_next_state = TABLE_RESET;   // self-healing
        endcase
    end

    //! Node table state register
    always_ff @(posedge i_clk) begin : table_state_register
        table_state <= table_next_state;
    end

    // ---------------- State outputs: job context ----------------
    //! Latches the job of a request / release; tracks the dry-run / commit pass and rollback; cleared in ALLOC_RESET
    always_ff @(posedge i_clk) begin : job_context
        if (allocator_in_reset) begin
            active_job      <= '0;
            job_fan_in      <= '0;
            job_neurons     <= '0;
            commit_pass     <= 1'b0;
            rollback_active <= 1'b0;
        end else if (watchdog_expired_pulse) begin
            rollback_active <= 1'b1;
        end else begin
            if (start_release) begin
                active_job      <= i_release_job;
                rollback_active <= 1'b0;
            end
            if (start_request) begin
                active_job  <= i_request_job;
                job_fan_in  <= i_request_fan_in;
                job_neurons <= i_request_neurons;
                commit_pass <= 1'b0;
            end
            if (dry_run_fits)          commit_pass     <= 1'b1;
            if (release_scan_finished) rollback_active <= 1'b0;
        end
    end

    // ---------------- State outputs: node scan ----------------
    //! Walks the node table and keeps the remaining / placed neuron counts of the current pass; cleared in ALLOC_RESET
    always_ff @(posedge i_clk) begin : node_scan
        if (allocator_in_reset) begin
            scan_index           <= '0;
            neurons_remaining    <= '0;
            next_first_neuron    <= '0;
            node_neuron_capacity <= '0;
            capacity_sum         <= '0;
        end else if (watchdog_expired_pulse) begin
            scan_index <= '0;                          // rollback scans from node 0
        end else begin
            if (start_release) scan_index <= '0;
            if (start_request) begin
                scan_index        <= '0;
                neurons_remaining <= i_request_neurons;
                next_first_neuron <= '0;
                capacity_sum      <= '0;
            end
            if (dry_run_fits) begin                    // job fits: rescan for the commit pass
                scan_index        <= '0;
                neurons_remaining <= job_neurons;
                next_first_neuron <= '0;
            end
            if (skip_node || take_nothing || release_scan_step) scan_index <= scan_index + 1'b1;
            if (capacity_without_limit) node_neuron_capacity <= current_node_neurons_free;
            if (divider_result)
                node_neuron_capacity <= (quotient_saturated < current_node_neurons_free) ? quotient_saturated
                                                                                         : current_node_neurons_free;
            if (take_dry_run) begin
                neurons_remaining <= neurons_remaining - neurons_to_take;
                capacity_sum      <= capacity_sum + neurons_to_take;
                scan_index        <= scan_index + 1'b1;
            end
            if (assignment_accepted) begin
                next_first_neuron <= next_first_neuron + assignment_neuron_count_reg;
                neurons_remaining <= neurons_remaining - assignment_neuron_count_reg;
                scan_index        <= scan_index + 1'b1;
            end
        end
    end

    // ---------------- State outputs: divider start ----------------
    //! One-cycle start pulse for the weight-limit division; low in ALLOC_RESET
    always_ff @(posedge i_clk) begin : divider_start_pulse
        if (allocator_in_reset) divider_start <= 1'b0;
        else                    divider_start <= !watchdog_expired_pulse && capacity_needs_divide;
    end

    // ---------------- State outputs: node table ----------------
    //! Claims nodes on accepted assignments, frees them on release / rollback; the table write port wins; cleared in TABLE_RESET
    always_ff @(posedge i_clk) begin : node_table
        if (table_in_reset) begin
            for (int k = 0; k < MAX_NODES; k++) begin
                node_present[k]                <= 1'b0;
                node_job[k]                    <= '0;
                node_neurons_free[k]           <= '0;
                node_synapse_capacity[k]       <= '0;
                node_synapses_used[k]          <= '0;
                node_fill_threshold_percent[k] <= 8'd70;
                node_allocated_neurons[k]      <= '0;
                node_allocated_synapses[k]     <= '0;
            end
        end else begin
            if (!watchdog_expired_pulse && assignment_accepted) begin
                node_job[node_index]                <= active_job;
                node_neurons_free[node_index]       <= current_node_neurons_free - assignment_neuron_count_reg;
                node_synapses_used[node_index]      <= current_node_synapses_used + assignment_neuron_count_reg * job_fan_in;
                node_allocated_neurons[node_index]  <= assignment_neuron_count_reg;
                node_allocated_synapses[node_index] <= assignment_neuron_count_reg * job_fan_in;
            end
            if (!watchdog_expired_pulse && release_node_match) begin
                node_job[node_index]                <= '0;
                node_neurons_free[node_index]       <= current_node_neurons_free + current_node_allocated_neurons;
                node_synapses_used[node_index]      <= current_node_synapses_used - current_node_allocated_synapses;
                node_allocated_neurons[node_index]  <= '0;
                node_allocated_synapses[node_index] <= '0;
            end
            if (i_table_write_enable) begin
                node_present[i_table_write_addr]                <= i_table_write_data.present;
                node_job[i_table_write_addr]                    <= i_table_write_data.job;
                node_neurons_free[i_table_write_addr]           <= i_table_write_data.neurons_free;
                node_synapse_capacity[i_table_write_addr]       <= i_table_write_data.synapse_capacity;
                node_synapses_used[i_table_write_addr]          <= i_table_write_data.synapses_used;
                node_fill_threshold_percent[i_table_write_addr] <= i_table_write_data.fill_threshold_percent;
                node_allocated_neurons[i_table_write_addr]      <= '0;
                node_allocated_synapses[i_table_write_addr]     <= '0;
            end
        end
    end

    // ---------------- Outputs ----------------
    //! Assignment stream registers: load a beat on take_emit, clear on accept / abort / illegal state; cleared in ALLOC_RESET
    always_ff @(posedge i_clk) begin : assignment_registers
        if (allocator_in_reset) begin
            assignment_valid_reg        <= 1'b0;
            assignment_node_reg         <= '0;
            assignment_first_neuron_reg <= '0;
            assignment_neuron_count_reg <= '0;
            assignment_last_reg         <= 1'b0;
        end else if (watchdog_expired_pulse) begin
            assignment_valid_reg <= 1'b0;
        end else if (take_emit) begin
            assignment_valid_reg        <= 1'b1;
            assignment_node_reg         <= 8'(scan_index);
            assignment_first_neuron_reg <= next_first_neuron;
            assignment_neuron_count_reg <= neurons_to_take;
            assignment_last_reg         <= (neurons_to_take == neurons_remaining);
        end else if (assignment_accepted || state_illegal) begin
            assignment_valid_reg <= 1'b0;
        end
    end

    //! Completion registers: done / success / watchdog abort / capacity, nodes used, release done; cleared in ALLOC_RESET
    always_ff @(posedge i_clk) begin : completion_registers
        if (allocator_in_reset) begin
            done_pulse_reg         <= 1'b0;
            success_reg            <= 1'b0;
            watchdog_abort_reg     <= 1'b0;
            capacity_available_reg <= '0;
            nodes_used_reg         <= '0;
            release_done_pulse_reg <= 1'b0;
        end else begin
            done_pulse_reg         <= 1'b0;
            release_done_pulse_reg <= 1'b0;
            if (!watchdog_expired_pulse) begin
                if (start_request)       nodes_used_reg <= '0;
                if (assignment_accepted) nodes_used_reg <= nodes_used_reg + 1'b1;
                if (request_rejected || request_placed) begin
                    done_pulse_reg         <= 1'b1;
                    success_reg            <= request_placed;
                    watchdog_abort_reg     <= 1'b0;
                    capacity_available_reg <= capacity_sum;
                end
                if (release_scan_finished) begin
                    if (rollback_active) begin         // watchdog abort fully rolled back
                        done_pulse_reg         <= 1'b1;
                        success_reg            <= 1'b0;
                        watchdog_abort_reg     <= 1'b1;
                        capacity_available_reg <= '0;
                    end else begin
                        release_done_pulse_reg <= 1'b1;
                    end
                end
            end
        end
    end

    // ---------------- Final assigns ----------------
    // idle / ready are decoded from the state register: request_ready must
    // drop in the same cycle as release_valid (a release has priority).
    // All three are low in ALLOC_RESET.
    assign o_idle                    = (allocator_state == ALLOC_IDLE);
    assign o_release_ready           = o_idle;
    assign o_request_ready           = o_idle && !i_release_valid;
    assign o_assignment_valid        = assignment_valid_reg;
    assign o_assignment_node         = assignment_node_reg;
    assign o_assignment_first_neuron = assignment_first_neuron_reg;
    assign o_assignment_neuron_count = assignment_neuron_count_reg;
    assign o_assignment_last         = assignment_last_reg;
    assign o_done_pulse              = done_pulse_reg;
    assign o_success                 = success_reg;
    assign o_watchdog_abort          = watchdog_abort_reg;
    assign o_capacity_available      = capacity_available_reg;
    assign o_nodes_used              = nodes_used_reg;
    assign o_release_done_pulse      = release_done_pulse_reg;
    assign o_watchdog_event_pulse    = watchdog_expired_pulse;   // already registered in the watchdog
endmodule
