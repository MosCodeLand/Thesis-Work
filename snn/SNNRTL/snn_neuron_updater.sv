`timescale 1ns/1ps
//! snn_neuron_updater - runs one timestep of the local neurons and sends their spikes.
//!
//! On i_tick_pulse (timestep t) it:
//!  1. waits until every spike of timestep t-1 and every persistent spike that
//!     reached the core has been accumulated (input buffer and accumulator drained
//!     for bank t mod 2 and the persistent bank),
//!  2. updates every local neuron n = 0 .. i_neuron_count-1, one per clock:
//!       sum     = bank[t mod 2][n] + persistent[n]
//!       current = (sum * scale(n)) >>> 8 + bias(n)
//!       LIF update (snn_lif_neuron); membrane written back; bank[t mod 2][n] cleared
//!     and records every neuron that fired (global ID = i_first_neuron_id + n),
//!  3. sends the spikes: PKT_SPIKE frames for normal neurons, either once to
//!     i_spike_destination (target mask 0, e.g. broadcast) or one unicast copy per
//!     node in i_spike_target_mask (only the boards that use them), then
//!     neurons, then PKT_OUT frames (dst = i_output_destination) for output
//!     neurons; up to 510 spikes per frame, 2 per beat, header.arg = t,
//!  4. pulses o_tick_done_pulse after the last frame's tlast handshake.
//! i_clear_request_pulse (CORE_REG_CONTROL) clears membranes and all three
//! accumulator banks once the accumulator is not processing.
//!
//! Bank ownership (o_bank_owned): the bank being updated while UPDATE_RUN /
//! UPDATE_RUN_DRAIN; the persistent bank while it is read (RUN) or cleared; all
//! banks while clearing. Reserved (the accumulator starts no new beat on it):
//! owned, plus EVERY bank from a clear request until its sweep has run, so a
//! spike received after the clear is never accumulated early and then wiped.
//! A clear that arrives during a timestep lets that timestep finish (on the
//! flushed input) and clears right after it; the host should clear only while
//! the network is stopped.
//!
//! Update FSM (update_state):
//!   UPDATE_RESET        held while i_rst is high
//!   UPDATE_CLEAR        writes 0 to every membrane and accumulator (also after reset)
//!   UPDATE_IDLE         waits for a tick or a clear request
//!   UPDATE_WAIT_CLEAR   waits until the accumulator finishes the beat it is working on, then clears.
//!                       A clear discards every spike received before it: the core flushes the
//!                       input buffer when the request arrives; later spikes wait and apply after it.
//!   UPDATE_WAIT_INPUT   waits until the inputs of this timestep are accumulated
//!   UPDATE_RUN          issues one neuron per clock
//!   UPDATE_RUN_DRAIN    last neuron leaves the pipeline
//!   UPDATE_SEND_SELECT  picks the next frame (spike list, then output list) or finishes
//!   UPDATE_SEND_HEADER  header beat on core_out
//!   UPDATE_SEND_FETCH   reads the next two spikes from the spike list
//!   UPDATE_SEND_LOAD    spike list data -> core_out register
//!   UPDATE_SEND_BEAT    payload beat on core_out
//!   UPDATE_DONE         o_tick_done_pulse
//! UPDATE_SEND_HEADER / UPDATE_SEND_BEAT wait on core_out (the network). A beat
//! once offered is never withdrawn (AXI-Stream rule): a stall is reported by a
//! progress watchdog (o_send_watchdog_pulse, diagnostic only); recovery belongs
//! to snn_node_controller (TX stream watchdog, timestep watchdog -> DONE error)
//! and the link watchdogs, which always drain the stream eventually.
module snn_neuron_updater import snn_pkg::*; #(
    parameter int  MAX_NEURONS          = 1024,                    //! local neurons (power of 2)
    parameter int  ACCUMULATOR_WIDTH    = 32,                      //! accumulator / membrane width
    parameter int  SEND_WATCHDOG_CYCLES = 1 << 20,                 //! clocks core_out may stall a frame (0 = off)
    localparam int NEURON_INDEX_WIDTH   = $clog2(MAX_NEURONS)      //! local neuron index bits
)(
    // ---------------- I/O ----------------
    input  logic                                i_clk,                       //! clock
    input  logic                                i_rst,                       //! synchronous reset, active high
    input  logic [7:0]                          i_node_id,                   //! this FPGA's node ID (header src)
    // timestep
    input  logic                                i_tick_pulse,                //! start timestep i_tick_timestep
    input  logic [31:0]                         i_tick_timestep,             //! timestep to compute
    output logic                                o_tick_done_pulse,           //! timestep finished (after the last tlast)
    output logic [31:0]                         o_current_timestep,          //! last timestep started
    input  logic                                i_clear_request_pulse,       //! clear membranes and accumulators
    output logic                                o_clear_active,              //! clear requested or in progress
    // configuration
    input  logic [15:0]                         i_neuron_count,              //! local neurons in use
    input  logic [31:0]                         i_first_neuron_id,           //! global ID of local neuron 0
    input  logic signed [31:0]                  i_threshold,                 //! firing threshold
    input  logic [15:0]                         i_beta_q15,                  //! membrane decay, Q15
    input  logic [7:0]                          i_spike_destination,         //! dst of PKT_SPIKE frames when the target mask is 0
    input  logic [63:0]                         i_spike_target_mask,         //! nodes 0..63 that get a copy of the PKT_SPIKE frames (0 = use dst)
    input  logic [7:0]                          i_output_destination,        //! dst of PKT_OUT frames
    output logic                                o_parameter_read_enable,     //! neuron parameter RAM read
    output logic [NEURON_INDEX_WIDTH-1:0]       o_parameter_read_address,    //! neuron to read
    input  logic [32:0]                         i_parameter_read_data,       //! {output, scale, bias} (one clock later)
    // accumulator banks
    input  logic [2:0]                          i_input_pending,             //! input buffer: beats waiting per tag
    input  logic                                i_accumulator_busy,          //! accumulator holds or processes a beat
    input  logic                                i_accumulator_fetching,      //! accumulator is fetching a beat (tag unknown)
    input  logic                                i_accumulator_processing,    //! accumulator processes a beat
    input  logic [1:0]                          i_accumulator_busy_tag,      //! tag of that beat
    output logic [2:0]                          o_bank_owned,                //! per tag: this module drives the bank's RAM ports
    output logic [2:0]                          o_bank_reserved,             //! per tag: the accumulator must not start a beat on it
    output logic                                o_update_bank,               //! bank of the timestep being updated
    output logic                                o_bank_read_enable,          //! read the update bank and the persistent bank
    output logic [NEURON_INDEX_WIDTH-1:0]       o_bank_read_address,         //! neuron to read
    input  logic signed [ACCUMULATOR_WIDTH-1:0] i_bank_read_data,            //! update bank value (one clock later)
    input  logic signed [ACCUMULATOR_WIDTH-1:0] i_persistent_read_data,      //! persistent bank value (one clock later)
    output logic [2:0]                          o_bank_clear_enable,         //! per tag: write 0 at o_bank_clear_address
    output logic [NEURON_INDEX_WIDTH-1:0]       o_bank_clear_address,        //! accumulator to clear
    // spike frames out
    output logic [63:0]                         o_core_out_tdata,            //! frames to the network: beat data
    output logic                                o_core_out_tlast,            //! frames to the network: last beat
    output logic                                o_core_out_tvalid,           //! frames to the network: beat valid
    input  logic                                i_core_out_tready,           //! frames to the network: beat accepted
    output logic                                o_send_watchdog_pulse        //! 1-clock pulse: core_out stalled, send aborted
);
    // ---------------- Signals ----------------
    localparam int  SPIKES_PER_FRAME = 510;                                  //! 255 beats x 2 spikes
    localparam logic [1:0] TAG_PERSISTENT = 2'd2;                            //! persistent bank tag

    typedef enum logic [3:0] {
        UPDATE_RESET, UPDATE_CLEAR, UPDATE_IDLE, UPDATE_WAIT_CLEAR, UPDATE_WAIT_INPUT,
        UPDATE_RUN, UPDATE_RUN_DRAIN, UPDATE_SEND_SELECT, UPDATE_SEND_HEADER,
        UPDATE_SEND_FETCH, UPDATE_SEND_LOAD, UPDATE_SEND_BEAT, UPDATE_DONE
    } update_state_e;                                                         //! update FSM states
    (* fsm_safe_state = "reset_state" *)
    update_state_e update_state = UPDATE_RESET;                               //! update FSM current state
    update_state_e update_next_state;                                         //! update FSM next state (combinational)
    logic          update_in_reset;                                           //! FSM is in UPDATE_RESET

    logic                            clear_pending;                           //! a clear was requested, not started
    logic                            tick_pending;                            //! a tick arrived, not started yet
    logic [31:0]                     tick_pending_timestep;                   //! its timestep
    logic                            inputs_drained;                          //! nothing left to accumulate for this timestep
    logic                            sending;                                 //! FSM is in a send state
    logic                            send_waiting;                            //! a beat is offered on core_out (watchdog armed)
    logic                            send_watchdog_expired;                   //! core_out made no progress
    logic [31:0]                     timestep;                                //! timestep being computed
    logic                            update_bank;                             //! bank of this timestep (t mod 2)
    logic [NEURON_INDEX_WIDTH-1:0]   neuron_index;                            //! neuron being issued / cleared
    logic                            last_neuron_issue;                       //! issuing the last neuron of the run
    logic                            last_clear;                              //! clearing the last neuron

    logic                            stage1_valid;                            //! pipeline stage 1 holds a neuron
    logic [NEURON_INDEX_WIDTH-1:0]   stage1_neuron;                           //! its index
    logic signed [ACCUMULATOR_WIDTH-1:0] input_sum;                           //! bank + persistent
    logic signed [ACCUMULATOR_WIDTH+16:0] scaled_product;                     //! input_sum * scale
    logic signed [ACCUMULATOR_WIDTH+16:0] scaled_shifted;                     //! scaled_product >>> 8
    logic signed [ACCUMULATOR_WIDTH-1:0] weighted_input;                      //! scaled + bias
    logic signed [ACCUMULATOR_WIDTH-1:0] membrane_read_data;                  //! membrane RAM read data
    logic signed [ACCUMULATOR_WIDTH-1:0] updated_membrane;                    //! LIF result
    logic                            neuron_spike;                            //! LIF fired
    logic                            neuron_is_output;                        //! stage-1 neuron is an output neuron
    logic                            membrane_write_enable;                   //! membrane RAM write strobe
    logic [NEURON_INDEX_WIDTH-1:0]   membrane_write_address;                  //! membrane RAM write address
    logic signed [ACCUMULATOR_WIDTH-1:0] membrane_write_data;                 //! membrane RAM write data

    logic [NEURON_INDEX_WIDTH:0]     list_count [2];                          //! spikes recorded per list (0 = spikes, 1 = outputs)
    logic                            list_write_enable;                       //! record a spike
    logic                            list_write_select;                       //! list being written
    logic [NEURON_INDEX_WIDTH:0]     list_write_index;                        //! position in that list
    logic [30:0]                     list_write_id;                           //! global ID recorded
    logic                            list_read_enable;                        //! read a spike pair
    logic [NEURON_INDEX_WIDTH-1:0]   list_read_address;                       //! {list, pair index}
    logic [30:0]                     list_even_read_data;                     //! spike 2k of the pair
    logic [30:0]                     list_odd_read_data;                      //! spike 2k+1 of the pair

    logic                            send_list;                               //! list being sent
    logic [NEURON_INDEX_WIDTH:0]     send_index;                              //! next spike of the list to send
    logic [NEURON_INDEX_WIDTH:0]     frame_end;                               //! end (exclusive) of the current frame
    logic [NEURON_INDEX_WIDTH:0]     frame_spikes;                            //! spikes of the next frame (combinational)
    logic                            frame_available;                         //! the current list has spikes left
    logic [5:0]                      target_cursor;                           //! node the spike list is being sent to (mask mode)
    logic [5:0]                      first_target;                            //! lowest node in the target mask
    logic [5:0]                      next_target;                             //! next node in the mask after target_cursor
    logic                            next_target_exists;                      //! the mask has a node after target_cursor
    logic [7:0]                      spike_frame_destination;                 //! dst of the PKT_SPIKE frame being built
    logic                            beat_taken;                              //! core_out handshake

    logic [63:0]                     core_out_tdata_reg;                      //! output register for o_core_out_tdata
    logic                            core_out_tlast_reg;                      //! output register for o_core_out_tlast
    logic                            core_out_tvalid_reg;                     //! output register for o_core_out_tvalid
    logic                            tick_done_pulse_reg;                     //! output register for o_tick_done_pulse
    logic [31:0]                     current_timestep_reg;                    //! output register for o_current_timestep

    // ---------------- Assigns ----------------
    assign update_in_reset   = (update_state == UPDATE_RESET);
    // while a clear is pending the input is frozen (every bank reserved, spikes before the clear
    // flushed): only the beat the accumulator is working on can still land
    assign inputs_drained    = clear_pending ? !i_accumulator_processing :
                               (!i_input_pending[{1'b0, update_bank}] && !i_input_pending[TAG_PERSISTENT] &&
                                !i_accumulator_fetching &&
                                !(i_accumulator_busy && (i_accumulator_busy_tag == {1'b0, update_bank} ||
                                                         i_accumulator_busy_tag == TAG_PERSISTENT)));
    assign last_neuron_issue = (neuron_index == NEURON_INDEX_WIDTH'(i_neuron_count - 1'b1));
    assign last_clear        = (neuron_index == NEURON_INDEX_WIDTH'(MAX_NEURONS - 1));
    assign sending           = (update_state == UPDATE_SEND_SELECT) || (update_state == UPDATE_SEND_HEADER) ||
                               (update_state == UPDATE_SEND_FETCH)  || (update_state == UPDATE_SEND_LOAD) ||
                               (update_state == UPDATE_SEND_BEAT);
    assign send_waiting      = core_out_tvalid_reg;
    assign beat_taken        = core_out_tvalid_reg && i_core_out_tready;
    assign frame_available   = (send_index < list_count[send_list]);
    assign spike_frame_destination = (i_spike_target_mask == '0) ? i_spike_destination : {2'b00, target_cursor};

    //! Target mask walk: lowest node, and the next node after target_cursor
    always_comb begin : target_search
        first_target       = '0;
        next_target        = '0;
        next_target_exists = 1'b0;
        for (int node = 63; node >= 0; node--) begin
            if (i_spike_target_mask[node]) first_target = 6'(node);
            if (i_spike_target_mask[node] && node > int'(target_cursor)) begin
                next_target        = 6'(node);
                next_target_exists = 1'b1;
            end
        end
    end
    assign frame_spikes      = ((list_count[send_list] - send_index) > (NEURON_INDEX_WIDTH+1)'(SPIKES_PER_FRAME)) ?
                               (NEURON_INDEX_WIDTH+1)'(SPIKES_PER_FRAME) : (list_count[send_list] - send_index);

    // LIF datapath (stage 1)
    assign input_sum        = i_bank_read_data + i_persistent_read_data;
    assign scaled_product   = input_sum * $signed({1'b0, i_parameter_read_data[31:16]});
    assign scaled_shifted   = scaled_product >>> 8;
    assign weighted_input   = scaled_shifted[ACCUMULATOR_WIDTH-1:0] + ACCUMULATOR_WIDTH'($signed(i_parameter_read_data[15:0]));
    assign neuron_is_output = i_parameter_read_data[32];

    assign membrane_write_enable  = (update_state == UPDATE_CLEAR) || stage1_valid;
    assign membrane_write_address = (update_state == UPDATE_CLEAR) ? neuron_index : stage1_neuron;
    assign membrane_write_data    = (update_state == UPDATE_CLEAR) ? '0 : updated_membrane;

    assign list_write_enable = stage1_valid && neuron_spike;
    assign list_write_select = neuron_is_output;
    assign list_write_index  = list_count[neuron_is_output];
    assign list_write_id     = 31'(i_first_neuron_id + 32'(stage1_neuron));
    assign list_read_enable  = (update_state == UPDATE_SEND_FETCH);
    assign list_read_address = {send_list, send_index[NEURON_INDEX_WIDTH-1:1]};

    // ---------------- Storage ----------------
    snn_simple_dual_port_ram #(.DATA_WIDTH(ACCUMULATOR_WIDTH), .DEPTH(MAX_NEURONS)) u_membrane_ram (
        .i_clk           (i_clk),
        .i_write_enable  (membrane_write_enable),
        .i_write_address (membrane_write_address),
        .i_write_data    (membrane_write_data),
        .i_read_enable   (update_state == UPDATE_RUN),
        .i_read_address  (neuron_index),
        .o_read_data     (membrane_read_data)
    );

    // spike lists: list l, spike k -> RAM (k mod 2), address {l, k / 2}; one pair per read
    snn_simple_dual_port_ram #(.DATA_WIDTH(31), .DEPTH(MAX_NEURONS)) u_spike_list_even_ram (
        .i_clk           (i_clk),
        .i_write_enable  (list_write_enable && !list_write_index[0]),
        .i_write_address ({list_write_select, list_write_index[NEURON_INDEX_WIDTH-1:1]}),
        .i_write_data    (list_write_id),
        .i_read_enable   (list_read_enable),
        .i_read_address  (list_read_address),
        .o_read_data     (list_even_read_data)
    );

    snn_simple_dual_port_ram #(.DATA_WIDTH(31), .DEPTH(MAX_NEURONS)) u_spike_list_odd_ram (
        .i_clk           (i_clk),
        .i_write_enable  (list_write_enable && list_write_index[0]),
        .i_write_address ({list_write_select, list_write_index[NEURON_INDEX_WIDTH-1:1]}),
        .i_write_data    (list_write_id),
        .i_read_enable   (list_read_enable),
        .i_read_address  (list_read_address),
        .o_read_data     (list_odd_read_data)
    );

    snn_lif_neuron #(.ACCUMULATOR_WIDTH(ACCUMULATOR_WIDTH)) u_lif_neuron (
        .i_membrane       (membrane_read_data),
        .i_weighted_input (weighted_input),
        .i_beta_q15       (i_beta_q15),
        .i_threshold      (i_threshold),
        .o_membrane       (updated_membrane),
        .o_spike          (neuron_spike)
    );

    snn_progress_watchdog #(.COUNT_WIDTH(32)) u_send_watchdog (
        .i_clk           (i_clk),
        .i_rst           (i_rst),
        .i_limit_cycles  (32'(SEND_WATCHDOG_CYCLES)),
        .i_arm           (send_waiting),
        .i_progress      (beat_taken),
        .o_expired_pulse (send_watchdog_expired)
    );

    // ---------------- FSM: update ----------------
    //! Next-state logic: stay by default; reset has priority, then the transitions
    always_comb begin : update_next_state_logic
        update_next_state = update_state;
        if (i_rst) update_next_state = UPDATE_RESET;
        else case (update_state)
            UPDATE_RESET:       update_next_state = UPDATE_CLEAR;
            UPDATE_CLEAR:       if (last_clear) update_next_state = UPDATE_IDLE;
            UPDATE_IDLE:
                if (clear_pending)     update_next_state = UPDATE_WAIT_CLEAR;
                else if (tick_pending) update_next_state = UPDATE_WAIT_INPUT;
            UPDATE_WAIT_CLEAR:  if (!i_accumulator_processing) update_next_state = UPDATE_CLEAR;
            UPDATE_WAIT_INPUT:
                if (inputs_drained) begin
                    if (i_neuron_count == 16'd0) update_next_state = UPDATE_SEND_SELECT;
                    else                         update_next_state = UPDATE_RUN;
                end
            UPDATE_RUN:         if (last_neuron_issue) update_next_state = UPDATE_RUN_DRAIN;
            UPDATE_RUN_DRAIN:   update_next_state = UPDATE_SEND_SELECT;
            UPDATE_SEND_SELECT:   // a frame from the current list; else switch to the output list (stay); else done
                if (frame_available)        update_next_state = UPDATE_SEND_HEADER;
                else if (send_list == 1'b1) update_next_state = UPDATE_DONE;
            UPDATE_SEND_HEADER: if (beat_taken) update_next_state = UPDATE_SEND_FETCH;
            UPDATE_SEND_FETCH:  update_next_state = UPDATE_SEND_LOAD;
            UPDATE_SEND_LOAD:   update_next_state = UPDATE_SEND_BEAT;
            UPDATE_SEND_BEAT:
                if (beat_taken) begin
                    if (core_out_tlast_reg) update_next_state = UPDATE_SEND_SELECT;
                    else                    update_next_state = UPDATE_SEND_FETCH;
                end
            UPDATE_DONE:        update_next_state = UPDATE_IDLE;
            default:            update_next_state = UPDATE_RESET;   // self-healing
        endcase
    end

    //! Update state register (no reset branch: reset is a state)
    always_ff @(posedge i_clk) begin : update_state_register
        update_state <= update_next_state;
    end

    // ---------------- State outputs: timestep and clear request ----------------
    //! Latches the timestep on a tick; remembers a clear request until it starts
    always_ff @(posedge i_clk) begin : timestep_and_clear
        if (update_in_reset) begin
            timestep      <= '0;
            update_bank   <= 1'b0;
            clear_pending <= 1'b0;
            tick_pending          <= 1'b0;
            tick_pending_timestep <= '0;
        end else begin
            if (i_tick_pulse) begin
                tick_pending          <= 1'b1;
                tick_pending_timestep <= i_tick_timestep;
            end else if (update_state == UPDATE_IDLE && update_next_state == UPDATE_WAIT_INPUT) begin
                tick_pending          <= 1'b0;
            end
            if (update_state == UPDATE_IDLE && update_next_state == UPDATE_WAIT_INPUT) begin
                timestep    <= tick_pending_timestep;
                update_bank <= tick_pending_timestep[0];
            end
            if (i_clear_request_pulse)            clear_pending <= 1'b1;
            else if (update_state == UPDATE_WAIT_CLEAR) clear_pending <= 1'b0;
        end
    end

    // ---------------- State outputs: neuron walk and LIF pipeline ----------------
    //! Neuron index for the clear sweep and the run; stage 1 of the LIF pipeline
    always_ff @(posedge i_clk) begin : neuron_walk
        if (update_in_reset) begin
            neuron_index  <= '0;
            stage1_valid  <= 1'b0;
            stage1_neuron <= '0;
        end else begin
            if (update_state == UPDATE_CLEAR || update_state == UPDATE_RUN) neuron_index <= neuron_index + 1'b1;
            else                                                             neuron_index <= '0;
            stage1_valid  <= (update_state == UPDATE_RUN);
            stage1_neuron <= neuron_index;
        end
    end

    // ---------------- State outputs: spike lists ----------------
    //! Counts the spikes recorded per list; cleared when a timestep starts
    always_ff @(posedge i_clk) begin : spike_list_counts
        if (update_in_reset || update_state == UPDATE_WAIT_INPUT) begin
            list_count[0] <= '0;
            list_count[1] <= '0;
        end else if (list_write_enable) begin
            list_count[list_write_select] <= list_count[list_write_select] + 1'b1;
        end
    end

    // ---------------- State outputs: frame sender ----------------
    //! Walks the lists frame by frame: which list, next spike, end of the current frame
    always_ff @(posedge i_clk) begin : frame_sender
        if (update_in_reset || update_state == UPDATE_WAIT_INPUT) begin
            send_list     <= 1'b0;
            send_index    <= '0;
            frame_end     <= '0;
            target_cursor <= first_target;
        end else begin
            if (update_state == UPDATE_SEND_SELECT) begin
                if (frame_available) begin
                    frame_end <= send_index + frame_spikes;
                end else if (send_list == 1'b0 && i_spike_target_mask != '0 && next_target_exists && list_count[0] != '0) begin
                    target_cursor <= next_target;            // same spike list again, for the next target node
                    send_index    <= '0;
                end else if (send_list == 1'b0) begin
                    send_list  <= 1'b1;                      // spike list done: switch to the output list
                    send_index <= '0;
                end
            end
            if (update_state == UPDATE_SEND_BEAT && beat_taken) send_index <= send_index + 2'd2;
        end
    end

    // ---------------- Outputs ----------------
    //! Output registers: core_out beat (header from SEND_SELECT, payload from SEND_LOAD), done pulse, timestep
    always_ff @(posedge i_clk) begin : output_registers
        if (update_in_reset) begin
            core_out_tdata_reg   <= '0;
            core_out_tlast_reg   <= 1'b0;
            core_out_tvalid_reg  <= 1'b0;
            tick_done_pulse_reg  <= 1'b0;
            current_timestep_reg <= '0;
        end else begin
            if (update_state == UPDATE_SEND_SELECT && update_next_state == UPDATE_SEND_HEADER) begin
                if (send_list == 1'b0)
                    core_out_tdata_reg <= mk_hdr(PKT_SPIKE, spike_frame_destination, i_node_id, 8'((frame_spikes + 1'b1) >> 1), timestep);
                else
                    core_out_tdata_reg <= mk_hdr(PKT_OUT, i_output_destination, i_node_id, 8'((frame_spikes + 1'b1) >> 1), timestep);
                core_out_tlast_reg  <= 1'b0;
                core_out_tvalid_reg <= 1'b1;
            end else if (update_state == UPDATE_SEND_LOAD) begin
                core_out_tdata_reg  <= {(send_index + 1'b1 < frame_end), list_odd_read_data,
                                        1'b1, list_even_read_data};
                core_out_tlast_reg  <= (send_index + 2'd2 >= frame_end);
                core_out_tvalid_reg <= 1'b1;
            end else if (beat_taken) begin
                core_out_tvalid_reg <= 1'b0;
            end
            tick_done_pulse_reg <= (update_state == UPDATE_DONE);
            if (update_state == UPDATE_IDLE && update_next_state == UPDATE_WAIT_INPUT) current_timestep_reg <= tick_pending_timestep;
        end
    end

    // ---------------- Final assigns ----------------
    // owned: this module drives the RAM ports (clear sweep, LIF run)
    assign o_bank_owned[0] = (update_state == UPDATE_RESET) || (update_state == UPDATE_CLEAR) ||
                             ((update_state == UPDATE_RUN || update_state == UPDATE_RUN_DRAIN) && update_bank == 1'b0);
    assign o_bank_owned[1] = (update_state == UPDATE_RESET) || (update_state == UPDATE_CLEAR) ||
                             ((update_state == UPDATE_RUN || update_state == UPDATE_RUN_DRAIN) && update_bank == 1'b1);
    assign o_bank_owned[2] = (update_state == UPDATE_RESET) || (update_state == UPDATE_CLEAR) ||
                             (update_state == UPDATE_RUN)   || (update_state == UPDATE_RUN_DRAIN);
    // reserved: owned, or a clear is requested / about to sweep (finish the current beat, start no new one)
    assign o_bank_reserved[0] = o_bank_owned[0] || clear_pending || (update_state == UPDATE_WAIT_CLEAR);
    assign o_bank_reserved[1] = o_bank_owned[1] || clear_pending || (update_state == UPDATE_WAIT_CLEAR);
    assign o_bank_reserved[2] = o_bank_owned[2] || clear_pending || (update_state == UPDATE_WAIT_CLEAR);
    assign o_update_bank            = update_bank;
    assign o_bank_read_enable       = (update_state == UPDATE_RUN);
    assign o_bank_read_address      = neuron_index;
    assign o_bank_clear_enable      = (update_state == UPDATE_CLEAR) ? 3'b111 :
                                      stage1_valid ? (update_bank ? 3'b010 : 3'b001) : 3'b000;
    assign o_bank_clear_address     = (update_state == UPDATE_CLEAR) ? neuron_index : stage1_neuron;
    assign o_parameter_read_enable  = (update_state == UPDATE_RUN);
    assign o_parameter_read_address = neuron_index;
    assign o_clear_active           = clear_pending || (update_state == UPDATE_WAIT_CLEAR) ||
                                      (update_state == UPDATE_CLEAR) || (update_state == UPDATE_RESET);
    assign o_core_out_tdata         = core_out_tdata_reg;
    assign o_core_out_tlast         = core_out_tlast_reg;
    assign o_core_out_tvalid        = core_out_tvalid_reg;
    assign o_tick_done_pulse        = tick_done_pulse_reg;
    assign o_current_timestep       = current_timestep_reg;
    assign o_send_watchdog_pulse    = send_watchdog_expired && sending;
endmodule
