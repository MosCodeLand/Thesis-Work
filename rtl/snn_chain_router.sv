// ---------------------------------------------------------------------------
// snn_chain_router - 3-port packet switch for a chain of FPGAs
// ---------------------------------------------------------------------------
//! 3-port packet switch for a CHAIN of FPGAs.
//!
//! Ports: 0 = local (this FPGA's node controller), 1 = link A, 2 = link B
//! (either link may face the master).
//!
//! **Routing.** The master (ID 0) may sit anywhere in the chain; its link A
//! leads to side A, link B to side B. Enumeration numbers the boards by
//! distance from the master, alternating between the sides (snn_pkg "Chain
//! layout"), and tells every node side_a_count / side_b_count, so the side
//! of any ID is known (side_of_node). On the header beat:
//! - dst == NODE_BROADCAST -> local + every other up link (from local: + all links)
//! - dst == node_id        -> local
//! - master                -> link A if dst is on side A, else link B
//! - daughter              -> downstream port if dst is on this node's side
//!                            and further out (dst > node_id, IDs grow outward),
//!                            otherwise upstream (the master, the other side,
//!                            or a board closer to the master)
//!
//! A packet is forwarded hop by hop until it reaches the matching ID.
//! Undeliverable packets are dropped whole and counted.
//! FLAG_HOP packets bypass ID routing (enumeration): from a link -> local;
//! from local -> the physical port named in dst (1 = A, 2 = B).
//!
//! **Per-input FSM** (one per input port, `input_state[3]`), illegal
//! encodings -> ROUTER_INPUT_RESET:
//! - ROUTER_INPUT_RESET   : held while rst is high (any state -> RESET on rst);
//!                          that input's ownership/beat masks are cleared; when ALL
//!                          three inputs are in RESET the shared registers (output
//!                          ownership, round-robin pointer, frame counters) are
//!                          cleared too. rst low -> IDLE
//! - ROUTER_INPUT_IDLE    : header waiting; when all its outputs are free -> FORWARD
//!                          (no outputs = drop: FORWARD with an empty mask consumes the frame)
//! - ROUTER_INPUT_FORWARD : beats copied to every owned output; tlast -> IDLE
//! - ROUTER_INPUT_ABORT   : watchdog: the sender stalled mid-frame. Each owned
//!                          output gets a terminator beat (tlast=1, tuser=1) so
//!                          downstream framing stays intact; then the outputs
//!                          are released -> DISCARD
//! - ROUTER_INPUT_DISCARD : the rest of the dead frame is thrown away until its tlast
//!
//! **Watchdog per input:** armed in FORWARD while the INPUT has no data
//! (sender starved mid-frame). Output backpressure is not a fault here; the
//! links downstream have their own watchdogs.
//!
//! **Self-check:** an output owned by an input that is not forwarding (or
//! aborting) is an orphan (only possible after an upset); it is released
//! immediately.
//!
//! tuser travels with every beat: 1 on a last beat = frame aborted upstream.
//! Order is preserved per input->output pair (the barrier relies on it).
//!
//! The stream outputs and tready are combinational (the switch is a
//! same-cycle multiplexer between AXI-Stream handshakes); the counters are
//! registered.
`timescale 1ns/1ps
module snn_chain_router import snn_pkg::*; #(
    parameter int WATCHDOG_CYCLES = 4096                 //! cycles a forwarding input may starve mid-frame before the frame is aborted
)(
    // ---------------- I/O ----------------
    input  logic        i_clk,                             //! system clock
    input  logic        i_rst,                             //! synchronous reset, active high

    input  logic [7:0]  i_node_id,                         //! this node's chain ID (valid when node_id_valid)
    input  logic        i_node_id_valid,                   //! 1 = node_id assigned by enumeration (else only FLAG_HOP frames route)
    input  logic [1:0]  i_upstream_port,                   //! port facing the master: PORT_A / PORT_B / PORT_NONE
    input  logic [1:0]  i_downstream_port,                 //! port facing away from the master: PORT_A / PORT_B / PORT_NONE
    input  logic [7:0]  i_side_a_count,                    //! boards on the master's link A side (chain layout from enumeration)
    input  logic [7:0]  i_side_b_count,                    //! boards on the master's link B side (chain layout from enumeration)
    input  logic [1:0]  i_link_up,                         //! link status: [0] = link A, [1] = link B

    // local port
    input  logic [63:0] i_local_in_tdata,                  //! local -> router: beat data
    input  logic        i_local_in_tlast,                  //! local -> router: last beat of frame
    input  logic        i_local_in_tuser,                  //! local -> router: 1 on a last beat = frame aborted
    input  logic        i_local_in_tvalid,                 //! local -> router: beat valid
    output logic        o_local_in_tready,                 //! local -> router: router accepts the beat
    output logic [63:0] o_local_out_tdata,                 //! router -> local: beat data
    output logic        o_local_out_tlast,                 //! router -> local: last beat of frame
    output logic        o_local_out_tuser,                 //! router -> local: 1 on a last beat = frame aborted
    output logic [1:0]  o_local_out_source_port,           //! router -> local: port the current frame arrived on (0 local, 1 A, 2 B)
    output logic        o_local_out_tvalid,                //! router -> local: beat valid
    input  logic        i_local_out_tready,                //! router -> local: local accepts the beat
    // link A
    input  logic [63:0] i_link_a_in_tdata,                 //! link A -> router: beat data
    input  logic        i_link_a_in_tlast,                 //! link A -> router: last beat of frame
    input  logic        i_link_a_in_tuser,                 //! link A -> router: 1 on a last beat = frame aborted
    input  logic        i_link_a_in_tvalid,                //! link A -> router: beat valid
    output logic        o_link_a_in_tready,                //! link A -> router: router accepts the beat
    output logic [63:0] o_link_a_out_tdata,                //! router -> link A: beat data
    output logic        o_link_a_out_tlast,                //! router -> link A: last beat of frame
    output logic        o_link_a_out_tuser,                //! router -> link A: 1 on a last beat = frame aborted
    output logic        o_link_a_out_tvalid,               //! router -> link A: beat valid
    input  logic        i_link_a_out_tready,               //! router -> link A: link accepts the beat
    // link B
    input  logic [63:0] i_link_b_in_tdata,                 //! link B -> router: beat data
    input  logic        i_link_b_in_tlast,                 //! link B -> router: last beat of frame
    input  logic        i_link_b_in_tuser,                 //! link B -> router: 1 on a last beat = frame aborted
    input  logic        i_link_b_in_tvalid,                //! link B -> router: beat valid
    output logic        o_link_b_in_tready,                //! link B -> router: router accepts the beat
    output logic [63:0] o_link_b_out_tdata,                //! router -> link B: beat data
    output logic        o_link_b_out_tlast,                //! router -> link B: last beat of frame
    output logic        o_link_b_out_tuser,                //! router -> link B: 1 on a last beat = frame aborted
    output logic        o_link_b_out_tvalid,               //! router -> link B: beat valid
    input  logic        i_link_b_out_tready,               //! router -> link B: link accepts the beat

    output logic [15:0] o_dropped_frame_count,             //! frames with no deliverable output (saturating)
    output logic [15:0] o_forwarded_frame_count,           //! frames from a link sent on to a link (saturating)
    output logic [15:0] o_aborted_frame_count,             //! frames aborted by an input watchdog (saturating)
    output logic        o_watchdog_expired_pulse           //! 1-cycle pulse per input watchdog expiry
);
    // ---------------- Signals ----------------
    // ports packed into arrays, index = port number (0 local, 1 link A, 2 link B)
    logic [2:0][63:0] input_tdata;                       //! per input: beat data
    logic [2:0]       input_tlast;                       //! per input: last beat
    logic [2:0]       input_tuser;                       //! per input: abort flag
    logic [2:0]       input_tvalid;                      //! per input: beat valid
    logic [2:0]       input_tready;                      //! per input: router accepts the beat
    logic [2:0][63:0] output_tdata;                      //! per output: beat data
    logic [2:0]       output_tlast;                      //! per output: last beat
    logic [2:0]       output_tuser;                      //! per output: abort flag
    logic [2:0]       output_tvalid;                     //! per output: beat valid
    logic [2:0]       output_tready;                     //! per output: sink accepts the beat
    logic [2:0]       port_up;                           //! per port: usable (local always, links when up)

    // route computation
    logic [2:0][2:0]  route_request;                     //! [p]: outputs input p's header beat must go to (bit q = output q)
    snn_hdr_t         route_header;                      //! header beat being decoded (loop temporary)
    logic [1:0]       route_direction_port;              //! port chosen for a unicast (loop temporary)
    logic             node_side;                         //! side of the master this node is on (daughters)
    logic [2:0]       destination_side;                  //! per input: side of the master its header's destination is on (continuous assigns: no function calls inside always_comb)

    // per-input FSMs
    (* fsm_safe_state = "reset_state" *)
    router_input_state_e input_state [3];                //! per input: current FSM state (starts in ROUTER_INPUT_RESET, see input_state_initial_value)
    router_input_state_e input_next_state [3];           //! per input: next FSM state (combinational)
    logic [2:0]       input_forwarding;                  //! per input: state is ROUTER_INPUT_FORWARD
    logic [2:0]       input_aborting;                    //! per input: state is ROUTER_INPUT_ABORT
    logic [2:0]       input_discarding;                  //! per input: state is ROUTER_INPUT_DISCARD
    logic [2:0]       input_idle;                        //! per input: state is ROUTER_INPUT_IDLE
    logic [2:0]       input_in_reset;                    //! per input: state is ROUTER_INPUT_RESET
    logic             router_in_reset;                   //! all three input FSMs are in ROUTER_INPUT_RESET (module reset: clears the shared registers)

    // output ownership
    logic [8:0]       owned_output_mask;                 //! [p*3+q]: input p owns output q for its current frame
    logic [8:0]       beat_taken_mask;                   //! [p*3+q]: output q already took input p's current beat
    logic [2:0]       output_owned;                      //! per output: owned by some input
    logic [2:0][1:0]  output_owner;                      //! per output: index of the owning input
    logic [2:0]       output_owner_live;                 //! per output: owned and the owner is forwarding or aborting
    logic [1:0]       output_owner_index;                //! owner of the output being evaluated (loop temporary)
    logic [2:0]       grant_request;                     //! request of the granted input (loop temporary)

    // round-robin grant: an input starts only when ALL its outputs are free
    logic [1:0]       round_robin_first;                 //! input that has first pick this cycle (rotates 0,1,2)
    logic [2:0]       input_grant;                       //! per input: header granted its outputs this cycle
    logic [2:0]       grant_busy_outputs;                //! outputs owned or already granted (loop temporary)
    int               grant_input_index;                 //! input being considered (loop temporary)

    // data path
    logic [2:0]       input_fire;                        //! per input: beat accepted this cycle
    logic [2:0]       input_all_outputs_took;            //! per input: every owned output has taken (or is taking) the beat

    // watchdogs
    logic [2:0]       watchdog_arm;                      //! per input: forwarding but the sender has no data
    logic [2:0]       watchdog_expired;                  //! per input: watchdog expiry pulse

    // counters
    logic [1:0]       dropped_this_cycle;                //! frames dropped this cycle (0..3)
    logic [1:0]       forwarded_this_cycle;              //! link->link frames started this cycle (0..3)
    logic [1:0]       aborted_this_cycle;                //! frames aborted this cycle (0..3)
    logic [15:0]      dropped_frame_count_reg;           //! output register for dropped_frame_count
    logic [15:0]      forwarded_frame_count_reg;         //! output register for forwarded_frame_count
    logic [15:0]      aborted_frame_count_reg;           //! output register for aborted_frame_count

    // ---------------- Assigns ----------------
    assign input_tdata  = {i_link_b_in_tdata,  i_link_a_in_tdata,  i_local_in_tdata};
    assign input_tlast  = {i_link_b_in_tlast,  i_link_a_in_tlast,  i_local_in_tlast};
    assign input_tuser  = {i_link_b_in_tuser,  i_link_a_in_tuser,  i_local_in_tuser};
    assign input_tvalid = {i_link_b_in_tvalid, i_link_a_in_tvalid, i_local_in_tvalid};
    assign output_tready = {i_link_b_out_tready, i_link_a_out_tready, i_local_out_tready};
    assign port_up = {i_link_up[1], i_link_up[0], 1'b1};
    assign node_side           = side_of_node(i_node_id, i_side_a_count, i_side_b_count);
    assign destination_side[0] = side_of_node(i_local_in_tdata[55:48],  i_side_a_count, i_side_b_count);
    assign destination_side[1] = side_of_node(i_link_a_in_tdata[55:48], i_side_a_count, i_side_b_count);
    assign destination_side[2] = side_of_node(i_link_b_in_tdata[55:48], i_side_a_count, i_side_b_count);

    //! Per-input state flags (packed copies of the unpacked FSM state array)
    always @* begin : input_state_flags
        for (int p = 0; p < 3; p++) begin
            input_in_reset[p]   = (input_state[p] == ROUTER_INPUT_RESET);
            input_idle[p]       = (input_state[p] == ROUTER_INPUT_IDLE);
            input_forwarding[p] = (input_state[p] == ROUTER_INPUT_FORWARD);
            input_aborting[p]   = (input_state[p] == ROUTER_INPUT_ABORT);
            input_discarding[p] = (input_state[p] == ROUTER_INPUT_DISCARD);
        end
    end

    assign router_in_reset = &input_in_reset;

    // ---------------- Route computation (on the header beat) ----------------
    //! Destination outputs for the beat at the head of every input
    always_comb begin : route_computation
        for (int p = 0; p < 3; p++) begin
            route_header         = input_tdata[p];
            route_request[p]     = 3'b000;
            route_direction_port = PORT_NONE;
            if (route_header.flags[FLAG_HOP]) begin
                if (p != 0)                                       route_request[p] = 3'b001;
                else if (route_header.dst == 8'd1 && port_up[1])  route_request[p] = 3'b010;
                else if (route_header.dst == 8'd2 && port_up[2])  route_request[p] = 3'b100;
            end else if (i_node_id_valid) begin
                if (route_header.dst == NODE_BROADCAST) begin
                    if (p == 0) route_request[p] = port_up;
                    else        route_request[p] = port_up & ~(3'b001 << p);
                end else if (route_header.dst == i_node_id) begin
                    route_request[p] = 3'b001;
                end else begin
                    if (i_node_id == 8'd0)                                                        // master: pick the side
                        route_direction_port = (destination_side[p] == SIDE_A) ? PORT_A : PORT_B;
                    else if (destination_side[p] == node_side && route_header.dst > i_node_id)     // further out on my side
                        route_direction_port = i_downstream_port;
                    else                                                                        // master, other side, or closer in
                        route_direction_port = i_upstream_port;
                    if (route_direction_port != PORT_NONE && route_direction_port != 2'(p) && port_up[route_direction_port])
                        route_request[p] = 3'b001 << route_direction_port;
                end
            end
        end
    end

    // ---------------- Round-robin grant ----------------
    //! Grants idle inputs whose outputs are all free, starting at round_robin_first
    always @* begin : round_robin_grant
        input_grant        = '0;
        grant_busy_outputs = output_owned;
        for (int k = 0; k < 3; k++) begin
            grant_input_index = (int'(round_robin_first) + k) % 3;
            if (input_idle[grant_input_index] && input_tvalid[grant_input_index]
                && ((route_request[grant_input_index] & grant_busy_outputs) == 3'b000)) begin
                input_grant[grant_input_index] = 1'b1;
                grant_busy_outputs             = grant_busy_outputs | route_request[grant_input_index];
            end
        end
    end

    // ---------------- Data path ----------------
    //! Output multiplexers (owner's beat, or a terminator while aborting) and input tready
    always @* begin : data_path
        for (int q = 0; q < 3; q++) begin
            output_owner_index   = output_owner[q];
            output_owner_live[q] = output_owned[q] && (input_forwarding[output_owner_index] || input_aborting[output_owner_index]);
            if (output_owner_live[q] && input_aborting[output_owner_index]) begin
                output_tdata[q]  = 64'd0;
                output_tlast[q]  = 1'b1;
                output_tuser[q]  = 1'b1;
                output_tvalid[q] = ~beat_taken_mask[int'(output_owner_index) * 3 + q];
            end else begin
                output_tdata[q]  = input_tdata[output_owner_index];
                output_tlast[q]  = input_tlast[output_owner_index];
                output_tuser[q]  = input_tuser[output_owner_index];
                output_tvalid[q] = output_owner_live[q] & input_tvalid[output_owner_index]
                                   & ~beat_taken_mask[int'(output_owner_index) * 3 + q];
            end
        end
        for (int p = 0; p < 3; p++) begin
            input_all_outputs_took[p] = 1'b1;
            for (int q = 0; q < 3; q++)
                if (owned_output_mask[p*3+q] && !beat_taken_mask[p*3+q] && !output_tready[q])
                    input_all_outputs_took[p] = 1'b0;
            if (input_forwarding[p])       input_tready[p] = input_all_outputs_took[p];
            else if (input_discarding[p])  input_tready[p] = 1'b1;
            else                           input_tready[p] = 1'b0;
            input_fire[p] = input_tvalid[p] & input_tready[p];
        end
    end

    // ---------------- Watchdogs (one per input) ----------------
    assign watchdog_arm = input_forwarding & ~input_tvalid;

    genvar gp;                                           //! input index of the watchdog generate loop
    generate
        for (gp = 0; gp < 3; gp++) begin : g_input_watchdog
            snn_progress_watchdog #(.COUNT_WIDTH(32)) u_input_watchdog (
                .i_clk           (i_clk),
                .i_rst           (i_rst),
                .i_limit_cycles  (32'(WATCHDOG_CYCLES)),
                .i_arm           (watchdog_arm[gp]),
                .i_progress      (input_tvalid[gp]),
                .o_expired_pulse (watchdog_expired[gp]));
        end
    endgenerate

    // ---------------- FSM: per-input state ----------------
    //! Next-state logic for all three inputs: reset first, else stay by default, then the transitions
    always @* begin : input_next_state_logic
        for (int p = 0; p < 3; p++) begin
            input_next_state[p] = router_input_state_e'(input_state[p]);   // cast: Icarus needs it for array-to-array enum copies
            if (i_rst) input_next_state[p] = ROUTER_INPUT_RESET;
            else case (input_state[p])
                ROUTER_INPUT_RESET:
                    input_next_state[p] = ROUTER_INPUT_IDLE;    // leave reset once rst is low
                ROUTER_INPUT_IDLE:
                    if (input_grant[p]) input_next_state[p] = ROUTER_INPUT_FORWARD;
                ROUTER_INPUT_FORWARD:
                    if (watchdog_expired[p])                  input_next_state[p] = ROUTER_INPUT_ABORT;
                    else if (input_fire[p] && input_tlast[p]) input_next_state[p] = ROUTER_INPUT_IDLE;
                ROUTER_INPUT_ABORT:
                    if (input_all_outputs_took[p]) input_next_state[p] = ROUTER_INPUT_DISCARD;
                ROUTER_INPUT_DISCARD:
                    if (input_fire[p] && input_tlast[p]) input_next_state[p] = ROUTER_INPUT_IDLE;
                default:
                    input_next_state[p] = ROUTER_INPUT_RESET;  // self-healing: illegal encoding -> reset
            endcase
        end
    end

    //! Power-up value of the input FSMs (FPGA INIT / sim start): ROUTER_INPUT_RESET. An initial loop stands in for a
    //! declaration initialiser because Icarus cannot initialise a whole unpacked array
    initial begin : input_state_initial_value
        for (int p = 0; p < 3; p++) input_state[p] = ROUTER_INPUT_RESET;
    end

    //! State register for all three input FSMs (no reset branch: rst acts through the next-state logic)
    always_ff @(posedge i_clk) begin : input_state_register
        for (int p = 0; p < 3; p++) input_state[p] <= input_next_state[p];
    end

    // ---------------- State outputs: round-robin pointer ----------------
    //! Rotates the first-pick input every cycle (0, 1, 2, 0, ...); back to 0 while all inputs are in RESET
    always_ff @(posedge i_clk) begin : round_robin_pointer
        if (router_in_reset) round_robin_first <= '0;
        else                 round_robin_first <= (round_robin_first == 2'd2) ? 2'd0 : round_robin_first + 2'd1;
    end

    // ---------------- State outputs: output ownership ----------------
    //! Output ownership and per-output beat tracking; orphan release first, then inputs 0..2 (later writes win);
    //! an input in RESET clears its own masks, all inputs in RESET also clear the shared ownership registers
    always_ff @(posedge i_clk) begin : output_ownership
        if (router_in_reset) begin
            owned_output_mask <= '0;
            beat_taken_mask   <= '0;
            output_owned      <= '0;
            output_owner      <= '0;
        end else begin
            // self-check: release orphaned outputs (an owner in RESET is not live)
            for (int q = 0; q < 3; q++)
                if (output_owned[q] && !output_owner_live[q]) output_owned[q] <= 1'b0;

            for (int p = 0; p < 3; p++) begin
                if (input_in_reset[p]) begin
                    for (int q = 0; q < 3; q++) begin
                        owned_output_mask[p*3+q] <= 1'b0;
                        beat_taken_mask[p*3+q]   <= 1'b0;
                    end
                end else if (input_idle[p]) begin
                    if (input_grant[p]) begin
                        grant_request = route_request[p];
                        for (int q = 0; q < 3; q++) begin
                            owned_output_mask[p*3+q] <= grant_request[q];
                            beat_taken_mask[p*3+q]   <= 1'b0;
                            if (grant_request[q]) begin
                                output_owned[q] <= 1'b1;
                                output_owner[q] <= 2'(p);
                            end
                        end
                    end
                end else if (input_forwarding[p]) begin
                    if (watchdog_expired[p]) begin
                        for (int q = 0; q < 3; q++) beat_taken_mask[p*3+q] <= 1'b0;
                    end else if (input_fire[p]) begin
                        for (int q = 0; q < 3; q++) beat_taken_mask[p*3+q] <= 1'b0;
                        if (input_tlast[p])
                            for (int q = 0; q < 3; q++) if (owned_output_mask[p*3+q]) output_owned[q] <= 1'b0;
                    end else begin
                        for (int q = 0; q < 3; q++)
                            if (owned_output_mask[p*3+q] && output_tvalid[q] && output_tready[q])
                                beat_taken_mask[p*3+q] <= 1'b1;
                    end
                end else if (input_aborting[p]) begin
                    if (input_all_outputs_took[p]) begin
                        for (int q = 0; q < 3; q++) begin
                            beat_taken_mask[p*3+q] <= 1'b0;
                            if (owned_output_mask[p*3+q]) output_owned[q] <= 1'b0;
                        end
                    end else begin
                        for (int q = 0; q < 3; q++)
                            if (owned_output_mask[p*3+q] && output_tvalid[q] && output_tready[q])
                                beat_taken_mask[p*3+q] <= 1'b1;
                    end
                end
            end
        end
    end

    // ---------------- State outputs: event counts ----------------
    //! Per-cycle event sums (several inputs can drop / forward / abort in one cycle)
    always_comb begin : event_sums
        dropped_this_cycle   = '0;
        forwarded_this_cycle = '0;
        aborted_this_cycle   = '0;
        for (int p = 0; p < 3; p++) begin
            if (input_grant[p] && route_request[p] == 3'b000)                     dropped_this_cycle   = dropped_this_cycle + 1'b1;
            if (input_grant[p] && p != 0 && (route_request[p] & 3'b110) != 3'b000) forwarded_this_cycle = forwarded_this_cycle + 1'b1;
            if (watchdog_expired[p] && input_forwarding[p])                       aborted_this_cycle   = aborted_this_cycle + 1'b1;
        end
    end

    // ---------------- Outputs ----------------
    //! Output registers: saturating frame counters; cleared while all inputs are in RESET
    always_ff @(posedge i_clk) begin : output_registers
        if (router_in_reset) begin
            dropped_frame_count_reg   <= '0;
            forwarded_frame_count_reg <= '0;
            aborted_frame_count_reg   <= '0;
        end else begin
            dropped_frame_count_reg   <= (dropped_frame_count_reg   > 16'hFFFC) ? 16'hFFFF : dropped_frame_count_reg   + 16'(dropped_this_cycle);
            forwarded_frame_count_reg <= (forwarded_frame_count_reg > 16'hFFFC) ? 16'hFFFF : forwarded_frame_count_reg + 16'(forwarded_this_cycle);
            aborted_frame_count_reg   <= (aborted_frame_count_reg   > 16'hFFFC) ? 16'hFFFF : aborted_frame_count_reg   + 16'(aborted_this_cycle);
        end
    end

    // ---------------- Final assigns ----------------
    // Stream outputs and tready are combinational: the router is a same-cycle
    // switch between AXI-Stream handshakes (tready must follow the sinks).
    assign {o_link_b_in_tready, o_link_a_in_tready, o_local_in_tready} = input_tready;
    assign {o_link_b_out_tdata,  o_link_a_out_tdata,  o_local_out_tdata}  = output_tdata;
    assign {o_link_b_out_tlast,  o_link_a_out_tlast,  o_local_out_tlast}  = output_tlast;
    assign {o_link_b_out_tuser,  o_link_a_out_tuser,  o_local_out_tuser}  = output_tuser;
    assign {o_link_b_out_tvalid, o_link_a_out_tvalid, o_local_out_tvalid} = output_tvalid;
    assign o_local_out_source_port  = output_owner[0];     // owner register of the local output
    assign o_watchdog_expired_pulse = |watchdog_expired;   // OR of registered watchdog pulses
    assign o_dropped_frame_count    = dropped_frame_count_reg;
    assign o_forwarded_frame_count  = forwarded_frame_count_reg;
    assign o_aborted_frame_count    = aborted_frame_count_reg;
endmodule
