`timescale 1ns/1ps
//! snn_synapse_accumulator - adds the weights of incoming spikes to the target neurons' accumulators.
//!
//! Takes committed beats from snn_spike_input_buffer (two spike entries each).
//! For every valid entry (source neuron s) and every projection p with
//! first(p) <= s < first(p) + count(p), it walks the targets j = 0 .. targets(p)-1:
//!   accumulator[tag][target_first(p) + j] += weight[base(p) + (s - first(p)) * targets(p) + j]
//! A projection whose targets (target_first + targets > i_neuron_count) or weight
//! rows (base + sources * targets > WEIGHT_DEPTH) do not fit is ignored and sets
//! o_config_error (sticky until reset) instead of wrapping into other neurons.
//! One synapse per clock. The accumulator read-modify-write is a 2-stage
//! pipeline (issue reads -> add and write); a read that misses the write of
//! the clock before is corrected by forwarding.
//!
//! The accumulator banks are shared with snn_neuron_updater, which owns a bank
//! while it reads/clears it (i_bank_owned). A beat whose bank is owned waits
//! in ACCUMULATE_WAIT_BANK; the updater never waits on this module while it
//! owns a bank, so the wait always ends.
//!
//! Accumulate FSM (accumulate_state):
//!   ACCUMULATE_RESET      held while i_rst is high
//!   ACCUMULATE_IDLE       pops the next beat when one is available
//!   ACCUMULATE_FETCH      beat data arrives from the buffer RAM; latched (dropped on a flush)
//!   ACCUMULATE_WAIT_BANK  waits until the beat's bank is not owned by the updater (dropped on a flush)
//!   ACCUMULATE_MATCH      tests (entry, projection); a hit computes the weight row
//!   ACCUMULATE_SYNAPSES   one synapse per clock along the weight row
//!   ACCUMULATE_DRAIN      lets the last write leave the pipeline
module snn_synapse_accumulator #(
    parameter int  PROJECTION_COUNT     = 4,                         //! projection table entries
    parameter int  NEURON_INDEX_WIDTH   = 10,                        //! local neuron index bits
    parameter int  WEIGHT_INDEX_WIDTH   = 17,                        //! weight index bits
    parameter int  ACCUMULATOR_WIDTH    = 32,                        //! accumulator width
    parameter int  WEIGHT_DEPTH         = 1 << WEIGHT_INDEX_WIDTH,   //! weights stored (bound for the projection check)
    localparam int PROJECTION_INDEX_WIDTH = (PROJECTION_COUNT > 1) ? $clog2(PROJECTION_COUNT) : 1  //! projection index bits
)(
    // ---------------- I/O ----------------
    input  logic                                   i_clk,                        //! clock
    input  logic                                   i_rst,                        //! synchronous reset, active high
    // input buffer
    input  logic                                   i_beat_available,             //! buffer has a committed beat
    output logic                                   o_beat_pop,                   //! take the next beat
    input  logic [63:0]                            i_beat_data,                  //! popped beat (one clock after the pop)
    input  logic                                   i_flush,                      //! core clear: drop a beat not yet started
    input  logic [1:0]                             i_beat_tag,                   //! popped beat's bank tag
    // projection table (from the core registers)
    input  logic [PROJECTION_COUNT-1:0][31:0]      i_projection_source_first,    //! per projection: first source neuron ID
    input  logic [PROJECTION_COUNT-1:0][31:0]      i_projection_source_count,    //! per projection: source neurons
    input  logic [PROJECTION_COUNT-1:0][31:0]      i_projection_weight_base,     //! per projection: weight index of source 0, target 0
    input  logic [PROJECTION_COUNT-1:0][15:0]      i_projection_target_first,    //! per projection: first local target neuron
    input  logic [PROJECTION_COUNT-1:0][15:0]      i_projection_target_count,    //! per projection: target neurons per source
    input  logic [15:0]                            i_neuron_count,               //! local neurons in use (targets must be below)
    // bank ownership
    input  logic [2:0]                             i_bank_owned,                 //! per tag: the updater owns that bank
    // weight memory read port
    output logic                                   o_weight_read_enable,         //! read a weight
    output logic [WEIGHT_INDEX_WIDTH-1:0]          o_weight_read_index,          //! weight index
    input  logic signed [15:0]                     i_weight_read_data,           //! weight (one clock after the read)
    // accumulator bank port (the core routes it to the bank of o_accumulator_tag)
    output logic [1:0]                             o_accumulator_tag,            //! bank being accumulated
    output logic                                   o_accumulator_read_enable,    //! read an accumulator
    output logic [NEURON_INDEX_WIDTH-1:0]          o_accumulator_read_address,   //! accumulator to read
    input  logic signed [ACCUMULATOR_WIDTH-1:0]    i_accumulator_read_data,      //! accumulator value (one clock after the read)
    output logic                                   o_accumulator_write_enable,   //! write an accumulator
    output logic [NEURON_INDEX_WIDTH-1:0]          o_accumulator_write_address,  //! accumulator to write
    output logic signed [ACCUMULATOR_WIDTH-1:0]    o_accumulator_write_data,     //! new accumulator value
    // status
    output logic                                   o_busy,                       //! holding or processing a beat
    output logic                                   o_fetching,                   //! beat being fetched (tag not known yet)
    output logic                                   o_processing,                 //! working on a beat (not waiting for its bank)
    output logic [1:0]                             o_busy_tag,                   //! tag of the beat held / processed
    output logic                                   o_config_error                //! a spike hit a projection that does not fit (sticky)
);
    // ---------------- Signals ----------------
    typedef enum logic [2:0] {
        ACCUMULATE_RESET, ACCUMULATE_IDLE, ACCUMULATE_FETCH, ACCUMULATE_WAIT_BANK,
        ACCUMULATE_MATCH, ACCUMULATE_SYNAPSES, ACCUMULATE_DRAIN
    } accumulate_state_e;                                                         //! accumulate FSM states
    (* fsm_safe_state = "reset_state" *)
    accumulate_state_e accumulate_state = ACCUMULATE_RESET;                       //! accumulate FSM current state
    accumulate_state_e accumulate_next_state;                                     //! accumulate FSM next state (combinational)
    logic              accumulate_in_reset;                                       //! FSM is in ACCUMULATE_RESET
    logic              drop_fetched_beat;                                         //! a flush came while popping: drop the fetched beat

    logic [63:0]                     beat_entries;                                //! the two spike entries of the beat
    logic [1:0]                      beat_tag;                                    //! the beat's bank tag
    logic                            entry_index;                                 //! entry being matched (0 or 1)
    logic [PROJECTION_INDEX_WIDTH-1:0] projection_index;                          //! projection being matched
    logic                            match_done;                                  //! (entry, projection) walk finished
    logic [31:0]                     current_entry;                               //! spike entry being matched
    logic [30:0]                     source_id;                                   //! its source neuron ID
    logic [31:0]                     source_offset;                               //! source - first(p)
    logic                            projection_hit;                              //! current entry is a source of a valid projection p
    logic                            projection_source_match;                     //! current entry is in projection p's source range
    logic                            projection_fits;                             //! projection p's targets and weights are in range
    logic [16:0]                     projection_target_end;                       //! target_first + targets
    logic [63:0]                     projection_weight_end;                       //! base + sources * targets
    logic                            config_error_reg;                            //! output register for o_config_error
    logic                            last_match;                                  //! (entry, projection) is the last pair
    logic [WEIGHT_INDEX_WIDTH-1:0]   weight_row_base;                             //! weight index of target 0 for this spike
    logic [NEURON_INDEX_WIDTH-1:0]   target_first;                                //! first target of the row
    logic [15:0]                     target_count;                                //! targets in the row
    logic [15:0]                     target_index;                                //! target being issued
    logic                            last_target;                                 //! target_index is the last target

    logic                            stage1_valid;                                //! pipeline stage 1 holds a synapse
    logic [NEURON_INDEX_WIDTH-1:0]   stage1_target;                               //! its target accumulator
    logic                            previous_write_valid;                        //! an accumulator was written last clock
    logic [NEURON_INDEX_WIDTH-1:0]   previous_write_address;                      //! its address
    logic signed [ACCUMULATOR_WIDTH-1:0] previous_write_data;                     //! its value
    logic signed [ACCUMULATOR_WIDTH-1:0] stage1_accumulator;                      //! accumulator value with forwarding
    logic signed [ACCUMULATOR_WIDTH-1:0] stage1_sum;                              //! accumulator + weight

    // ---------------- Assigns ----------------
    assign accumulate_in_reset = (accumulate_state == ACCUMULATE_RESET);
    assign current_entry  = entry_index ? beat_entries[63:32] : beat_entries[31:0];
    assign source_id      = current_entry[30:0];
    assign source_offset  = {1'b0, source_id} - i_projection_source_first[projection_index];
    assign projection_source_match = current_entry[31] && i_projection_target_count[projection_index] != 16'd0 &&
                                     {1'b0, source_id} >= i_projection_source_first[projection_index] &&
                                     source_offset < i_projection_source_count[projection_index];
    assign projection_target_end   = {1'b0, i_projection_target_first[projection_index]} +
                                     {1'b0, i_projection_target_count[projection_index]};
    assign projection_weight_end   = 64'(i_projection_weight_base[projection_index]) +
                                     64'(i_projection_source_count[projection_index]) * 64'(i_projection_target_count[projection_index]);
    assign projection_fits         = projection_target_end <= {1'b0, i_neuron_count} &&
                                     projection_weight_end <= 64'(WEIGHT_DEPTH);
    assign projection_hit          = projection_source_match && projection_fits;
    assign last_match     = entry_index && projection_index == PROJECTION_INDEX_WIDTH'(PROJECTION_COUNT - 1);
    assign last_target    = (target_index == target_count - 1'b1);
    assign stage1_accumulator = (previous_write_valid && previous_write_address == stage1_target) ?
                                previous_write_data : i_accumulator_read_data;
    assign stage1_sum     = stage1_accumulator + ACCUMULATOR_WIDTH'(i_weight_read_data);

    // ---------------- FSM: accumulate ----------------
    //! Next-state logic: stay by default; reset has priority, then the transitions
    always_comb begin : accumulate_next_state_logic
        accumulate_next_state = accumulate_state;
        if (i_rst) accumulate_next_state = ACCUMULATE_RESET;
        else case (accumulate_state)
            ACCUMULATE_RESET:     accumulate_next_state = ACCUMULATE_IDLE;
            ACCUMULATE_IDLE:      if (i_beat_available) accumulate_next_state = ACCUMULATE_FETCH;
            ACCUMULATE_FETCH:
                if (i_flush || drop_fetched_beat) accumulate_next_state = ACCUMULATE_IDLE;
                else                              accumulate_next_state = ACCUMULATE_WAIT_BANK;
            ACCUMULATE_WAIT_BANK:
                if (i_flush)                      accumulate_next_state = ACCUMULATE_IDLE;
                else if (!i_bank_owned[beat_tag]) accumulate_next_state = ACCUMULATE_MATCH;
            ACCUMULATE_MATCH:
                if (projection_hit)  accumulate_next_state = ACCUMULATE_SYNAPSES;
                else if (last_match) accumulate_next_state = ACCUMULATE_DRAIN;
            ACCUMULATE_SYNAPSES:
                if (last_target) begin
                    if (match_done) accumulate_next_state = ACCUMULATE_DRAIN;
                    else            accumulate_next_state = ACCUMULATE_MATCH;
                end
            ACCUMULATE_DRAIN:     accumulate_next_state = ACCUMULATE_IDLE;
            default:              accumulate_next_state = ACCUMULATE_RESET;   // self-healing
        endcase
    end

    //! Accumulate state register (no reset branch: reset is a state)
    always_ff @(posedge i_clk) begin : accumulate_state_register
        accumulate_state <= accumulate_next_state;
    end

    // ---------------- State outputs: beat and match walk ----------------
    //! Latches the beat, walks (entry, projection) pairs and sets up the weight row of a hit
    always_ff @(posedge i_clk) begin : match_walk
        if (accumulate_in_reset) begin
            beat_entries     <= '0;
            beat_tag         <= '0;
            drop_fetched_beat <= 1'b0;
            config_error_reg  <= 1'b0;
            entry_index      <= 1'b0;
            projection_index <= '0;
            match_done       <= 1'b0;
            weight_row_base  <= '0;
            target_first     <= '0;
            target_count     <= '0;
        end else begin
            drop_fetched_beat <= (accumulate_state == ACCUMULATE_IDLE) && i_beat_available && i_flush;
            if (accumulate_state == ACCUMULATE_FETCH) begin
                beat_entries     <= i_beat_data;
                beat_tag         <= i_beat_tag;
                entry_index      <= 1'b0;
                projection_index <= '0;
                match_done       <= 1'b0;
            end
            if (accumulate_state == ACCUMULATE_MATCH && projection_source_match && !projection_fits)
                config_error_reg <= 1'b1;
            if (accumulate_state == ACCUMULATE_MATCH) begin
                // advance to the next pair (the hit, if any, is processed in SYNAPSES)
                if (projection_index == PROJECTION_INDEX_WIDTH'(PROJECTION_COUNT - 1)) begin
                    projection_index <= '0;
                    entry_index      <= 1'b1;
                end else begin
                    projection_index <= projection_index + 1'b1;
                end
                match_done <= last_match;
                if (projection_hit) begin
                    weight_row_base <= WEIGHT_INDEX_WIDTH'(i_projection_weight_base[projection_index] +
                                                           source_offset * {16'd0, i_projection_target_count[projection_index]});
                    target_first    <= NEURON_INDEX_WIDTH'(i_projection_target_first[projection_index]);
                    target_count    <= i_projection_target_count[projection_index];
                end
            end
        end
    end

    // ---------------- State outputs: synapse pipeline ----------------
    //! Issues one synapse per clock in SYNAPSES; stage 1 adds the weight and writes back
    always_ff @(posedge i_clk) begin : synapse_pipeline
        if (accumulate_in_reset) begin
            target_index           <= '0;
            stage1_valid           <= 1'b0;
            stage1_target          <= '0;
            previous_write_valid   <= 1'b0;
            previous_write_address <= '0;
            previous_write_data    <= '0;
        end else begin
            if (accumulate_state == ACCUMULATE_MATCH)            target_index <= '0;
            else if (accumulate_state == ACCUMULATE_SYNAPSES)    target_index <= target_index + 1'b1;
            stage1_valid           <= (accumulate_state == ACCUMULATE_SYNAPSES);
            stage1_target          <= target_first + NEURON_INDEX_WIDTH'(target_index);
            previous_write_valid   <= stage1_valid && accumulate_state != ACCUMULATE_FETCH;
            previous_write_address <= stage1_target;
            previous_write_data    <= stage1_sum;
        end
    end

    // ---------------- Final assigns ----------------
    // RAM control is combinational: the RAMs register the reads themselves
    assign o_beat_pop                  = (accumulate_state == ACCUMULATE_IDLE) && i_beat_available;
    assign o_weight_read_enable        = (accumulate_state == ACCUMULATE_SYNAPSES);
    assign o_weight_read_index         = weight_row_base + WEIGHT_INDEX_WIDTH'(target_index);
    assign o_accumulator_tag           = beat_tag;
    assign o_accumulator_read_enable   = (accumulate_state == ACCUMULATE_SYNAPSES);
    assign o_accumulator_read_address  = target_first + NEURON_INDEX_WIDTH'(target_index);
    assign o_accumulator_write_enable  = stage1_valid;
    assign o_accumulator_write_address = stage1_target;
    assign o_accumulator_write_data    = stage1_sum;
    assign o_busy                      = !(accumulate_state == ACCUMULATE_IDLE || accumulate_state == ACCUMULATE_RESET);
    assign o_fetching                  = (accumulate_state == ACCUMULATE_FETCH);
    assign o_processing                = o_busy && accumulate_state != ACCUMULATE_WAIT_BANK;
    assign o_busy_tag                  = beat_tag;
    assign o_config_error              = config_error_reg;
endmodule
