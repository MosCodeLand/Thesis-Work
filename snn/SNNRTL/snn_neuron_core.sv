`timescale 1ns/1ps
//! snn_neuron_core - event-driven LIF neuron core for one FPGA of the SNN fabric.
//!
//! Drop-in core for snn_node_top (neuron-core contract, docs/ARCHITECTURE_REVIEW.md):
//!   core_in   spike frames (PKT_SPIKE) from the network, header included
//!   core_out  PKT_SPIKE frames to other cores, PKT_OUT frames to the host
//!   tick      i_core_tick_pulse / i_core_tick_timestep -> o_core_tick_done
//!   weight write port (PKT_WR): registers, neuron parameters and weights,
//!             memory map in snn_pkg (CORE_REGION_*, CORE_REG_*)
//!
//!   core_in -> snn_spike_input_buffer -> snn_synapse_accumulator -> accumulator banks
//!                                                                         |
//!   tick -> snn_neuron_updater (LIF over all local neurons) <-------------+
//!                  |
//!                  +-> core_out (spike / output frames), o_core_tick_done
//!
//! Event driven: an incoming spike costs one clock per target synapse; neurons
//! that receive nothing cost one clock each per timestep (the LIF update).
//! Spikes of timestep t accumulate into bank (t+1) mod 2 while the core is
//! still computing t, so input never waits for output (no cross-FPGA deadlock).
//! Persistent spikes (FLAG_PERSISTENT) go to a third bank that is added every
//! timestep: a static image is sent once per inference, not once per timestep.
//!
//! Storage (block RAM): weights (WEIGHT_DEPTH x 16, written 4 per 64-bit word),
//! neuron parameters, membranes, 3 accumulator banks, 2 spike lists, input buffer.
//!
//! Config FSM (config_state): CONFIG_RESET (registers to defaults while i_rst is
//! high) -> CONFIG_RUN (accepts every write, one per clock). o_weight_memory_idle
//! is low while a clear (CORE_REG_CONTROL) is pending or running.
module snn_neuron_core import snn_pkg::*; #(
    parameter int  MAX_NEURONS          = 1024,                     //! local neurons (power of 2, at most 32768)
    parameter int  WEIGHT_DEPTH         = 131072,                   //! 16-bit weights (multiple of 4, power of 2)
    parameter int  PROJECTION_COUNT     = 4,                        //! projection table entries
    parameter int  INPUT_BUFFER_BEATS   = 512,                      //! input buffer, payload beats (>= 256)
    parameter int  SEND_WATCHDOG_CYCLES = 1 << 20,                  //! clocks core_out may stall a frame (0 = off)
    localparam int NEURON_INDEX_WIDTH   = $clog2(MAX_NEURONS),      //! local neuron index bits
    localparam int WEIGHT_INDEX_WIDTH   = $clog2(WEIGHT_DEPTH),     //! weight index bits
    localparam int WEIGHT_WORDS         = WEIGHT_DEPTH / 4,         //! 64-bit weight words
    localparam int WEIGHT_WORD_WIDTH    = WEIGHT_INDEX_WIDTH - 2    //! weight word address bits
)(
    // ---------------- I/O ----------------
    input  logic        i_clk,                                      //! system clock
    input  logic        i_rst,                                      //! synchronous reset, active high
    input  logic [7:0]  i_node_id,                                  //! this FPGA's node ID (header src of sent frames)
    // spike frames in (from snn_node_controller)
    input  logic [63:0] i_core_in_tdata,                            //! spike frames: beat data
    input  logic        i_core_in_tlast,                            //! spike frames: last beat
    input  logic        i_core_in_tuser,                            //! spike frames: 1 on the last beat = aborted, discard
    input  logic        i_core_in_tvalid,                           //! spike frames: beat valid
    output logic        o_core_in_tready,                           //! spike frames: beat accepted
    // frames out (to snn_node_controller)
    output logic [63:0] o_core_out_tdata,                           //! frames to the network: beat data
    output logic        o_core_out_tlast,                           //! frames to the network: last beat
    output logic        o_core_out_tvalid,                          //! frames to the network: beat valid
    input  logic        i_core_out_tready,                          //! frames to the network: beat accepted
    // timestep
    input  logic        i_core_tick_pulse,                          //! 1-clock pulse: compute timestep i_core_tick_timestep
    input  logic [31:0] i_core_tick_timestep,                       //! timestep to compute
    output logic        o_core_tick_done,                           //! 1-clock pulse: timestep done (after the last tlast)
    output logic [31:0] o_core_timestep,                            //! last timestep started
    // configuration / weight write port (PKT_WR)
    input  logic        i_weight_write_valid,                       //! write valid
    input  logic [63:0] i_weight_write_addr,                        //! write byte address (memory map in snn_pkg)
    input  logic [63:0] i_weight_write_data,                        //! write data
    output logic        o_weight_write_ready,                       //! write accepted
    output logic        o_weight_memory_idle,                       //! all writes have taken effect (no clear running)
    // status
    output logic [15:0] o_dropped_frame_count,                      //! aborted / non-spike input frames dropped (wraps)
    output logic        o_send_watchdog_pulse,                      //! 1-clock pulse: core_out stalled for SEND_WATCHDOG_CYCLES (diagnostic)
    output logic        o_config_error                              //! a spike hit a projection that does not fit (sticky until reset)
);
    // ---------------- Signals ----------------
    typedef enum logic {CONFIG_RESET, CONFIG_RUN} config_state_e;   //! config FSM states
    (* fsm_safe_state = "reset_state" *)
    config_state_e config_state = CONFIG_RESET;                     //! config FSM current state
    config_state_e config_next_state;                               //! config FSM next state (combinational)
    logic          config_in_reset;                                 //! FSM is in CONFIG_RESET

    // configuration registers
    logic                              write_taken;                 //! weight write handshake
    logic [3:0]                        write_region;                //! address[27:24]
    logic [20:0]                       write_word;                  //! address[23:3]
    logic                              clear_request_pulse;         //! CORE_REG_CONTROL bit 0 written
    logic [31:0]                       first_neuron_id;             //! global ID of local neuron 0
    logic [15:0]                       neuron_count;                //! local neurons in use
    logic signed [31:0]                threshold;                   //! firing threshold
    logic [15:0]                       beta_q15;                    //! membrane decay
    logic [7:0]                        spike_destination;           //! dst of PKT_SPIKE frames
    logic [7:0]                        output_destination;          //! dst of PKT_OUT frames
    logic [63:0]                       spike_target_mask;           //! nodes that get a unicast copy of the spike frames
    logic [PROJECTION_COUNT-1:0][31:0] projection_source_first;     //! per projection: first source ID
    logic [PROJECTION_COUNT-1:0][31:0] projection_source_count;     //! per projection: source count
    logic [PROJECTION_COUNT-1:0][31:0] projection_weight_base;      //! per projection: weight base index
    logic [PROJECTION_COUNT-1:0][15:0] projection_target_first;     //! per projection: first target
    logic [PROJECTION_COUNT-1:0][15:0] projection_target_count;     //! per projection: target count

    // input buffer <-> accumulator
    logic        beat_available;                                    //! buffer has a committed beat
    logic        beat_pop;                                          //! accumulator takes a beat
    logic [63:0] beat_data;                                         //! popped beat
    logic [1:0]  beat_tag;                                          //! popped beat's tag
    logic [2:0]  input_pending;                                     //! per tag: beats waiting

    // weights
    logic                           weight_read_enable;             //! accumulator reads a weight
    logic [WEIGHT_INDEX_WIDTH-1:0]  weight_read_index;              //! weight index
    logic [63:0]                    weight_word;                    //! weight RAM read word (4 weights)
    logic [1:0]                     weight_lane;                    //! lane of the weight read last clock
    logic signed [15:0]             weight_read_data;               //! selected weight

    // accumulator side of the banks
    logic [1:0]                     accumulator_tag;                //! bank the accumulator works on
    logic                           accumulator_read_enable;        //! accumulator read strobe
    logic [NEURON_INDEX_WIDTH-1:0]  accumulator_read_address;       //! accumulator read address
    logic signed [31:0]             accumulator_read_data;          //! bank value for the accumulator
    logic                           accumulator_write_enable;       //! accumulator write strobe
    logic [NEURON_INDEX_WIDTH-1:0]  accumulator_write_address;      //! accumulator write address
    logic signed [31:0]             accumulator_write_data;         //! accumulator write data
    logic                           accumulator_busy;               //! accumulator holds a beat
    logic                           accumulator_fetching;           //! accumulator fetching a beat
    logic                           accumulator_processing;         //! accumulator works on a beat
    logic [1:0]                     accumulator_busy_tag;           //! its tag

    // updater side of the banks
    logic [2:0]                     bank_owned;                     //! per bank: driven by the updater
    logic [2:0]                     bank_reserved;                  //! per bank: no new accumulator beat
    logic                           update_bank;                    //! bank of the timestep being updated
    logic                           bank_read_enable;               //! updater read strobe
    logic [NEURON_INDEX_WIDTH-1:0]  bank_read_address;              //! updater read address
    logic [2:0]                     bank_clear_enable;              //! updater clear strobes
    logic [NEURON_INDEX_WIDTH-1:0]  bank_clear_address;             //! updater clear address
    logic                           clear_active;                   //! clear pending / running

    // bank RAM read data (port multiplexers live in g_accumulator_bank)
    logic signed [31:0]             bank_0_read_data;               //! bank 0 read data
    logic signed [31:0]             bank_1_read_data;               //! bank 1 read data
    logic signed [31:0]             persistent_read_data;           //! persistent bank read data
    logic signed [31:0]             update_bank_read_data;          //! read data of the bank being updated

    // neuron parameters
    logic                           parameter_read_enable;          //! updater reads parameters
    logic [NEURON_INDEX_WIDTH-1:0]  parameter_read_address;         //! neuron
    logic [32:0]                    parameter_read_data;            //! {output, scale, bias}

    logic                           weight_write_ready_reg = 1'b0;  //! output register for o_weight_write_ready

    // ---------------- Assigns ----------------
    assign config_in_reset  = (config_state == CONFIG_RESET);
    assign write_taken      = i_weight_write_valid && o_weight_write_ready;
    assign write_region     = i_weight_write_addr[27:24];
    assign write_word       = i_weight_write_addr[23:3];
    assign clear_request_pulse = write_taken && write_region == CORE_REGION_REGISTERS &&
                                 write_word == 21'(CORE_REG_CONTROL) && i_weight_write_data[0];
    assign weight_read_data = weight_word[16*weight_lane +: 16];

    // ---------------- Engines ----------------
    snn_spike_input_buffer #(.DEPTH_BEATS(INPUT_BUFFER_BEATS)) u_input_buffer (
        .i_clk                 (i_clk),
        .i_rst                 (i_rst),
        .i_core_in_tdata       (i_core_in_tdata),
        .i_core_in_tlast       (i_core_in_tlast),
        .i_core_in_tuser       (i_core_in_tuser),
        .i_core_in_tvalid      (i_core_in_tvalid),
        .o_core_in_tready      (o_core_in_tready),
        .o_beat_available      (beat_available),
        .i_beat_pop            (beat_pop),
        .i_flush               (clear_request_pulse),
        .o_beat_data           (beat_data),
        .o_beat_tag            (beat_tag),
        .o_pending             (input_pending),
        .o_dropped_frame_count (o_dropped_frame_count)
    );

    snn_synapse_accumulator #(
        .PROJECTION_COUNT(PROJECTION_COUNT), .NEURON_INDEX_WIDTH(NEURON_INDEX_WIDTH),
        .WEIGHT_INDEX_WIDTH(WEIGHT_INDEX_WIDTH), .ACCUMULATOR_WIDTH(32), .WEIGHT_DEPTH(WEIGHT_DEPTH)
    ) u_synapse_accumulator (
        .i_clk                       (i_clk),
        .i_rst                       (i_rst),
        .i_beat_available            (beat_available),
        .o_beat_pop                  (beat_pop),
        .i_beat_data                 (beat_data),
        .i_flush                     (clear_request_pulse),
        .i_beat_tag                  (beat_tag),
        .i_projection_source_first   (projection_source_first),
        .i_projection_source_count   (projection_source_count),
        .i_projection_weight_base    (projection_weight_base),
        .i_projection_target_first   (projection_target_first),
        .i_projection_target_count   (projection_target_count),
        .i_neuron_count              (neuron_count),
        .i_bank_owned                (bank_reserved),
        .o_weight_read_enable        (weight_read_enable),
        .o_weight_read_index         (weight_read_index),
        .i_weight_read_data          (weight_read_data),
        .o_accumulator_tag           (accumulator_tag),
        .o_accumulator_read_enable   (accumulator_read_enable),
        .o_accumulator_read_address  (accumulator_read_address),
        .i_accumulator_read_data     (accumulator_read_data),
        .o_accumulator_write_enable  (accumulator_write_enable),
        .o_accumulator_write_address (accumulator_write_address),
        .o_accumulator_write_data    (accumulator_write_data),
        .o_busy                      (accumulator_busy),
        .o_fetching                  (accumulator_fetching),
        .o_processing                (accumulator_processing),
        .o_busy_tag                  (accumulator_busy_tag),
        .o_config_error              (o_config_error)
    );

    snn_neuron_updater #(.MAX_NEURONS(MAX_NEURONS), .ACCUMULATOR_WIDTH(32), .SEND_WATCHDOG_CYCLES(SEND_WATCHDOG_CYCLES)) u_neuron_updater (
        .i_clk                     (i_clk),
        .i_rst                     (i_rst),
        .i_node_id                 (i_node_id),
        .i_tick_pulse              (i_core_tick_pulse),
        .i_tick_timestep           (i_core_tick_timestep),
        .o_tick_done_pulse         (o_core_tick_done),
        .o_current_timestep        (o_core_timestep),
        .i_clear_request_pulse     (clear_request_pulse),
        .o_clear_active            (clear_active),
        .i_neuron_count            (neuron_count),
        .i_first_neuron_id         (first_neuron_id),
        .i_threshold               (threshold),
        .i_beta_q15                (beta_q15),
        .i_spike_destination       (spike_destination),
        .i_spike_target_mask       (spike_target_mask),
        .i_output_destination      (output_destination),
        .o_parameter_read_enable   (parameter_read_enable),
        .o_parameter_read_address  (parameter_read_address),
        .i_parameter_read_data     (parameter_read_data),
        .i_input_pending           (input_pending),
        .i_accumulator_busy        (accumulator_busy),
        .i_accumulator_fetching    (accumulator_fetching),
        .i_accumulator_processing  (accumulator_processing),
        .i_accumulator_busy_tag    (accumulator_busy_tag),
        .o_bank_owned              (bank_owned),
        .o_bank_reserved           (bank_reserved),
        .o_update_bank             (update_bank),
        .o_bank_read_enable        (bank_read_enable),
        .o_bank_read_address       (bank_read_address),
        .i_bank_read_data          (update_bank_read_data),
        .i_persistent_read_data    (persistent_read_data),
        .o_bank_clear_enable       (bank_clear_enable),
        .o_bank_clear_address      (bank_clear_address),
        .o_core_out_tdata          (o_core_out_tdata),
        .o_core_out_tlast          (o_core_out_tlast),
        .o_core_out_tvalid         (o_core_out_tvalid),
        .i_core_out_tready         (i_core_out_tready),
        .o_send_watchdog_pulse     (o_send_watchdog_pulse)
    );

    // ---------------- Storage ----------------
    snn_simple_dual_port_ram #(.DATA_WIDTH(64), .DEPTH(WEIGHT_WORDS)) u_weight_ram (
        .i_clk           (i_clk),
        .i_write_enable  (write_taken && write_region == CORE_REGION_WEIGHTS && write_word < 21'(WEIGHT_WORDS)),
        .i_write_address (write_word[WEIGHT_WORD_WIDTH-1:0]),
        .i_write_data    (i_weight_write_data),
        .i_read_enable   (weight_read_enable),
        .i_read_address  (weight_read_index[WEIGHT_INDEX_WIDTH-1:2]),
        .o_read_data     (weight_word)
    );

    snn_simple_dual_port_ram #(.DATA_WIDTH(33), .DEPTH(MAX_NEURONS)) u_parameter_ram (
        .i_clk           (i_clk),
        .i_write_enable  (write_taken && write_region == CORE_REGION_NEURONS && write_word < 21'(MAX_NEURONS)),
        .i_write_address (write_word[NEURON_INDEX_WIDTH-1:0]),
        .i_write_data    (i_weight_write_data[32:0]),
        .i_read_enable   (parameter_read_enable),
        .i_read_address  (parameter_read_address),
        .o_read_data     (parameter_read_data)
    );

    // accumulator banks: 0 and 1 alternate per timestep, 2 = persistent input
    for (genvar bank = 0; bank < 3; bank++) begin : g_accumulator_bank
        logic                          read_enable;                 //! RAM read strobe
        logic [NEURON_INDEX_WIDTH-1:0] read_address;                //! RAM read address
        logic                          write_enable;                //! RAM write strobe
        logic [NEURON_INDEX_WIDTH-1:0] write_address;               //! RAM write address
        logic signed [31:0]            write_data;                  //! RAM write data
        logic signed [31:0]            read_data;                   //! RAM read data

        //! Bank port multiplexer: the updater while it owns the bank, else the accumulator (for its tag)
        always_comb begin : bank_port_select
            if (bank_owned[bank]) begin
                read_enable   = bank_read_enable && (bank == 2 || bank == int'(update_bank));
                read_address  = bank_read_address;
                write_enable  = bank_clear_enable[bank];
                write_address = bank_clear_address;
                write_data    = '0;
            end else begin
                read_enable   = accumulator_read_enable && accumulator_tag == 2'(bank);
                read_address  = accumulator_read_address;
                write_enable  = accumulator_write_enable && accumulator_tag == 2'(bank);
                write_address = accumulator_write_address;
                write_data    = accumulator_write_data;
            end
        end

        snn_simple_dual_port_ram #(.DATA_WIDTH(32), .DEPTH(MAX_NEURONS)) u_bank_ram (
            .i_clk           (i_clk),
            .i_write_enable  (write_enable),
            .i_write_address (write_address),
            .i_write_data    (write_data),
            .i_read_enable   (read_enable),
            .i_read_address  (read_address),
            .o_read_data     (read_data)
        );
    end
    assign bank_0_read_data      = g_accumulator_bank[0].read_data;
    assign bank_1_read_data      = g_accumulator_bank[1].read_data;
    assign persistent_read_data  = g_accumulator_bank[2].read_data;
    assign update_bank_read_data = update_bank ? bank_1_read_data : bank_0_read_data;
    assign accumulator_read_data = (accumulator_tag == 2'd2) ? persistent_read_data :
                                   (accumulator_tag == 2'd1) ? bank_1_read_data : bank_0_read_data;

    // ---------------- FSM: config ----------------
    //! Next-state logic: reset has priority, then run
    always_comb begin : config_next_state_logic
        config_next_state = config_state;
        if (i_rst) config_next_state = CONFIG_RESET;
        else case (config_state)
            CONFIG_RESET: config_next_state = CONFIG_RUN;
            CONFIG_RUN:   config_next_state = CONFIG_RUN;
            default:      config_next_state = CONFIG_RESET;   // self-healing
        endcase
    end

    //! Config state register (no reset branch: reset is a state)
    always_ff @(posedge i_clk) begin : config_state_register
        config_state <= config_next_state;
    end

    // ---------------- State outputs: registers ----------------
    //! Register writes (region 0); defaults in reset
    always_ff @(posedge i_clk) begin : register_writes
        if (config_in_reset) begin
            first_neuron_id         <= '0;
            neuron_count            <= '0;
            threshold               <= 32'sd256;
            beta_q15                <= 16'd31130;
            spike_destination       <= NODE_BROADCAST;
            output_destination      <= 8'd0;
            spike_target_mask       <= '0;
            projection_source_first <= '0;
            projection_source_count <= '0;
            projection_weight_base  <= '0;
            projection_target_first <= '0;
            projection_target_count <= '0;
        end else if (write_taken && write_region == CORE_REGION_REGISTERS) begin
            if (write_word == 21'(CORE_REG_NEURONS)) begin
                first_neuron_id <= i_weight_write_data[31:0];
                neuron_count    <= (17'(i_weight_write_data[47:32]) > 17'(MAX_NEURONS)) ? 16'(MAX_NEURONS) : i_weight_write_data[47:32];
            end
            if (write_word == 21'(CORE_REG_LIF)) begin
                threshold <= i_weight_write_data[31:0];
                beta_q15  <= i_weight_write_data[47:32];
            end
            if (write_word == 21'(CORE_REG_DESTINATIONS)) begin
                spike_destination  <= i_weight_write_data[7:0];
                output_destination <= i_weight_write_data[15:8];
            end
            if (write_word == 21'(CORE_REG_SPIKE_TARGETS)) spike_target_mask <= i_weight_write_data;
            for (int projection = 0; projection < PROJECTION_COUNT; projection++) begin
                if (write_word == 21'(CORE_REG_PROJECTION + 2 * projection)) begin
                    projection_source_first[projection] <= i_weight_write_data[31:0];
                    projection_source_count[projection] <= i_weight_write_data[63:32];
                end
                if (write_word == 21'(CORE_REG_PROJECTION + 2 * projection + 1)) begin
                    projection_weight_base[projection]  <= i_weight_write_data[31:0];
                    projection_target_first[projection] <= i_weight_write_data[47:32];
                    projection_target_count[projection] <= i_weight_write_data[63:48];
                end
            end
        end
    end

    //! Weight lane of the read issued last clock (selects 16 bits of the 64-bit word)
    always_ff @(posedge i_clk) begin : weight_lane_register
        if (config_in_reset)         weight_lane <= '0;
        else if (weight_read_enable) weight_lane <= weight_read_index[1:0];
    end

    // ---------------- Outputs ----------------
    //! Output register: write ready (every write takes effect in one clock)
    always_ff @(posedge i_clk) begin : output_registers
        weight_write_ready_reg <= (config_next_state == CONFIG_RUN);
    end

    // ---------------- Final assigns ----------------
    assign o_weight_write_ready = weight_write_ready_reg;
    assign o_weight_memory_idle = !clear_active && !config_in_reset;
endmodule
