`timescale 1ns/1ps
//! snn_lif_dense_layer - serial dense layer of LIF neurons (single-FPGA reference engine).
//!
//! Every output neuron sees every input spike. One timestep walks the output
//! neurons one at a time: the weights of the active inputs are summed (one
//! weight per clock), the sum is scaled once, the bias is added and the
//! snn_lif_neuron update is written back:
//!   current(n) = ((sum of weight[n][i] for active i) * INPUT_SCALE_Q8) >>> 8 + bias(n)
//! Weight layout is output-neuron-major: weight address = n * INPUT_WIDTH + i.
//!
//! Storage is block RAM with a registered read (snn_simple_dual_port_ram):
//! weights, biases and membranes. Membranes persist across timesteps; they are
//! cleared by a sweep after reset and on i_clear_membranes.
//!
//! Layer FSM (layer_state):
//!   LAYER_RESET            held while i_rst is high; spike outputs and counts cleared
//!   LAYER_CLEAR_MEMBRANES  writes 0 to every membrane (after reset / i_clear_membranes)
//!   LAYER_IDLE             waits for i_timestep_start with i_input_valid
//!   LAYER_START_NEURON     reads the bias and membrane of neuron n, clears the sum
//!   LAYER_SUM_INPUTS       one weight read per clock, i = 0 .. INPUT_WIDTH-1
//!   LAYER_SUM_DRAIN        adds the last weight (1-clock read latency)
//!   LAYER_UPDATE           LIF update of neuron n, write back, next neuron or done
//! i_abort returns to LAYER_IDLE from anywhere (parent watchdog). The layer
//! never waits on anything outside itself, so it has no watchdog of its own.
module snn_lif_dense_layer #(
    parameter int    INPUT_WIDTH        = 784,                       //! input spikes
    parameter int    OUTPUT_WIDTH       = 128,                       //! output neurons
    parameter int    DATA_WIDTH         = 16,                        //! weight / bias width (signed Q8)
    parameter int    ACCUMULATOR_WIDTH  = 32,                        //! sum / membrane width
    parameter int    BETA_Q15           = 31130,                     //! membrane decay, Q15 (0.95)
    parameter int    THRESHOLD          = 256,                       //! firing threshold (1.0 in Q8)
    parameter int    INPUT_SCALE_Q8     = 256,                       //! input-current scale, Q8 (256 = 1.0)
    parameter        WEIGHT_FILE        = "",                        //! $readmemh weight image ("" = zero)
    parameter        BIAS_FILE          = "",                        //! $readmemh bias image ("" = zero)
    localparam int   WEIGHT_DEPTH       = INPUT_WIDTH * OUTPUT_WIDTH, //! weights stored
    localparam int   WEIGHT_ADDRESS_WIDTH = $clog2(WEIGHT_DEPTH),    //! weight address bits
    localparam int   NEURON_INDEX_WIDTH = (OUTPUT_WIDTH > 1) ? $clog2(OUTPUT_WIDTH) : 1,  //! neuron index bits
    localparam int   INPUT_INDEX_WIDTH  = (INPUT_WIDTH > 1) ? $clog2(INPUT_WIDTH) : 1     //! input index bits
)(
    // ---------------- I/O ----------------
    input  logic                         i_clk,                     //! clock
    input  logic                         i_rst,                     //! synchronous reset, active high
    input  logic                         i_abort,                   //! abandon the current timestep (parent watchdog)
    input  logic                         i_timestep_start,          //! start one timestep (needs i_input_valid)
    input  logic                         i_input_valid,             //! i_input_spikes is valid
    input  logic [INPUT_WIDTH-1:0]       i_input_spikes,            //! one bit per input, sampled at the start
    input  logic                         i_clear_spike_counts,      //! clear o_spike_counts (in LAYER_IDLE)
    input  logic                         i_clear_membranes,         //! clear every membrane (in LAYER_IDLE)
    input  logic                         i_weight_write_enable,     //! runtime weight write
    input  logic [31:0]                  i_weight_write_address,    //! weight address n * INPUT_WIDTH + i
    input  logic signed [DATA_WIDTH-1:0] i_weight_write_data,       //! weight value
    input  logic                         i_bias_write_enable,       //! runtime bias write
    input  logic [31:0]                  i_bias_write_address,      //! bias address = neuron index
    input  logic signed [DATA_WIDTH-1:0] i_bias_write_data,         //! bias value
    output logic                         o_layer_busy,              //! 1 = processing or clearing
    output logic                         o_layer_done_pulse,        //! 1-clock pulse: timestep finished
    output logic [OUTPUT_WIDTH-1:0]      o_output_spikes,           //! spikes of the last timestep (held until the next one)
    output logic [OUTPUT_WIDTH*16-1:0]   o_spike_counts             //! packed 16-bit spike count per neuron since the last clear
);
    // ---------------- Signals ----------------
    typedef enum logic [2:0] {
        LAYER_RESET, LAYER_CLEAR_MEMBRANES, LAYER_IDLE, LAYER_START_NEURON,
        LAYER_SUM_INPUTS, LAYER_SUM_DRAIN, LAYER_UPDATE
    } layer_state_e;                                                 //! layer FSM states
    (* fsm_safe_state = "reset_state" *)
    layer_state_e layer_state = LAYER_RESET;                         //! layer FSM current state
    layer_state_e layer_next_state;                                  //! layer FSM next state (combinational)
    logic         layer_in_reset;                                    //! FSM is in LAYER_RESET

    logic [NEURON_INDEX_WIDTH-1:0]      neuron_index;                //! neuron being processed / cleared
    logic                               last_neuron;                 //! neuron_index is the last neuron
    logic [INPUT_INDEX_WIDTH-1:0]       input_index;                 //! input whose weight is being read
    logic                               last_input;                  //! input_index is the last input
    logic [WEIGHT_ADDRESS_WIDTH-1:0]    weight_row_base;             //! neuron_index * INPUT_WIDTH
    logic [INPUT_WIDTH-1:0]             input_spikes_sampled;        //! input spikes sampled at timestep start
    logic                               weight_read_was_active;      //! the weight read last clock was for an active input
    logic signed [ACCUMULATOR_WIDTH-1:0] weight_sum;                 //! sum of active weights of this neuron
    logic signed [DATA_WIDTH-1:0]       weight_read_data;            //! weight RAM read data
    logic signed [DATA_WIDTH-1:0]       bias_read_data;              //! bias RAM read data
    logic signed [ACCUMULATOR_WIDTH-1:0] membrane_read_data;         //! membrane RAM read data
    logic                               membrane_write_enable;       //! membrane RAM write strobe
    logic signed [ACCUMULATOR_WIDTH-1:0] membrane_write_data;        //! membrane RAM write data
    logic signed [ACCUMULATOR_WIDTH+15:0] scaled_product;            //! weight_sum * INPUT_SCALE_Q8
    logic signed [ACCUMULATOR_WIDTH+15:0] scaled_shifted;            //! scaled_product >>> 8
    logic signed [ACCUMULATOR_WIDTH-1:0] weighted_input;             //! scaled sum + bias
    logic signed [ACCUMULATOR_WIDTH-1:0] updated_membrane;           //! membrane after the LIF update
    logic                               neuron_spike;                //! LIF update fires
    logic [15:0]                        spike_counts [OUTPUT_WIDTH]; //! spike count per neuron

    logic                               layer_busy_reg;              //! output register for o_layer_busy
    logic                               layer_done_pulse_reg;        //! output register for o_layer_done_pulse
    logic [OUTPUT_WIDTH-1:0]            output_spikes_reg;           //! output register for o_output_spikes

    // ---------------- Assigns ----------------
    assign layer_in_reset  = (layer_state == LAYER_RESET);
    assign last_neuron     = (neuron_index == NEURON_INDEX_WIDTH'(OUTPUT_WIDTH - 1));
    assign last_input      = (input_index == INPUT_INDEX_WIDTH'(INPUT_WIDTH - 1));
    assign scaled_product  = weight_sum * $signed(17'(INPUT_SCALE_Q8));
    assign scaled_shifted  = scaled_product >>> 8;
    assign weighted_input  = scaled_shifted[ACCUMULATOR_WIDTH-1:0] + ACCUMULATOR_WIDTH'(bias_read_data);
    assign membrane_write_enable = (layer_state == LAYER_CLEAR_MEMBRANES) || (layer_state == LAYER_UPDATE);
    assign membrane_write_data   = (layer_state == LAYER_UPDATE) ? updated_membrane : '0;

    // ---------------- Storage ----------------
    snn_simple_dual_port_ram #(.DATA_WIDTH(DATA_WIDTH), .DEPTH(WEIGHT_DEPTH), .INIT_FILE(WEIGHT_FILE)) u_weight_ram (
        .i_clk           (i_clk),
        .i_write_enable  (i_weight_write_enable && i_weight_write_address < WEIGHT_DEPTH),
        .i_write_address (i_weight_write_address[WEIGHT_ADDRESS_WIDTH-1:0]),
        .i_write_data    (i_weight_write_data),
        .i_read_enable   (layer_state == LAYER_SUM_INPUTS),
        .i_read_address  (weight_row_base + WEIGHT_ADDRESS_WIDTH'(input_index)),
        .o_read_data     (weight_read_data)
    );

    snn_simple_dual_port_ram #(.DATA_WIDTH(DATA_WIDTH), .DEPTH(OUTPUT_WIDTH), .INIT_FILE(BIAS_FILE)) u_bias_ram (
        .i_clk           (i_clk),
        .i_write_enable  (i_bias_write_enable && i_bias_write_address < OUTPUT_WIDTH),
        .i_write_address (i_bias_write_address[NEURON_INDEX_WIDTH-1:0]),
        .i_write_data    (i_bias_write_data),
        .i_read_enable   (layer_state == LAYER_START_NEURON),
        .i_read_address  (neuron_index),
        .o_read_data     (bias_read_data)
    );

    snn_simple_dual_port_ram #(.DATA_WIDTH(ACCUMULATOR_WIDTH), .DEPTH(OUTPUT_WIDTH)) u_membrane_ram (
        .i_clk           (i_clk),
        .i_write_enable  (membrane_write_enable),
        .i_write_address (neuron_index),
        .i_write_data    (membrane_write_data),
        .i_read_enable   (layer_state == LAYER_START_NEURON),
        .i_read_address  (neuron_index),
        .o_read_data     (membrane_read_data)
    );

    snn_lif_neuron #(.ACCUMULATOR_WIDTH(ACCUMULATOR_WIDTH)) u_lif_neuron (
        .i_membrane       (membrane_read_data),
        .i_weighted_input (weighted_input),
        .i_beta_q15       (16'(BETA_Q15)),
        .i_threshold      (ACCUMULATOR_WIDTH'(THRESHOLD)),
        .o_membrane       (updated_membrane),
        .o_spike          (neuron_spike)
    );

    // ---------------- FSM: layer ----------------
    //! Next-state logic: stay by default; reset has priority, then abort, then the transitions
    always_comb begin : layer_next_state_logic
        layer_next_state = layer_state;
        if (i_rst) layer_next_state = LAYER_RESET;
        else if (i_abort && layer_state != LAYER_RESET && layer_state != LAYER_CLEAR_MEMBRANES)
            layer_next_state = LAYER_IDLE;
        else case (layer_state)
            LAYER_RESET:           layer_next_state = LAYER_CLEAR_MEMBRANES;
            LAYER_CLEAR_MEMBRANES: if (last_neuron) layer_next_state = LAYER_IDLE;
            LAYER_IDLE:
                if (i_clear_membranes)                      layer_next_state = LAYER_CLEAR_MEMBRANES;
                else if (i_timestep_start && i_input_valid) layer_next_state = LAYER_START_NEURON;
            LAYER_START_NEURON:    layer_next_state = LAYER_SUM_INPUTS;
            LAYER_SUM_INPUTS:      if (last_input) layer_next_state = LAYER_SUM_DRAIN;
            LAYER_SUM_DRAIN:       layer_next_state = LAYER_UPDATE;
            LAYER_UPDATE:          if (last_neuron) layer_next_state = LAYER_IDLE; else layer_next_state = LAYER_START_NEURON;
            default:               layer_next_state = LAYER_RESET;   // self-healing
        endcase
    end

    //! Layer state register (no reset branch: reset is a state)
    always_ff @(posedge i_clk) begin : layer_state_register
        layer_state <= layer_next_state;
    end

    // ---------------- State outputs: neuron and input indexes ----------------
    //! Walks the neurons (clear sweep and timestep) and the inputs of one neuron
    always_ff @(posedge i_clk) begin : index_counters
        if (layer_in_reset || layer_next_state == LAYER_IDLE) begin
            neuron_index    <= '0;
            weight_row_base <= '0;
            input_index     <= '0;
        end else begin
            if (layer_state == LAYER_CLEAR_MEMBRANES) neuron_index <= neuron_index + 1'b1;
            if (layer_state == LAYER_UPDATE) begin
                neuron_index    <= neuron_index + 1'b1;
                weight_row_base <= weight_row_base + WEIGHT_ADDRESS_WIDTH'(INPUT_WIDTH);
            end
            if (layer_state == LAYER_START_NEURON) input_index <= '0;
            else if (layer_state == LAYER_SUM_INPUTS && !last_input) input_index <= input_index + 1'b1;
        end
    end

    // ---------------- State outputs: weight sum ----------------
    //! Samples the inputs at timestep start and sums the weights of the active inputs
    always_ff @(posedge i_clk) begin : weight_summation
        if (layer_in_reset) begin
            input_spikes_sampled   <= '0;
            weight_read_was_active <= 1'b0;
            weight_sum             <= '0;
        end else begin
            if (layer_state == LAYER_IDLE && i_timestep_start && i_input_valid) input_spikes_sampled <= i_input_spikes;
            weight_read_was_active <= (layer_state == LAYER_SUM_INPUTS) && input_spikes_sampled[input_index];
            if (layer_state == LAYER_START_NEURON) weight_sum <= '0;
            else if (weight_read_was_active)       weight_sum <= weight_sum + ACCUMULATOR_WIDTH'(weight_read_data);
        end
    end

    // ---------------- State outputs: spike counts ----------------
    //! Per-neuron spike counters; cleared in reset and on i_clear_spike_counts while idle
    //! (only the neuron being updated changes; the clear loop runs only when clearing)
    always_ff @(posedge i_clk) begin : spike_counters
        if (layer_in_reset || (layer_state == LAYER_IDLE && i_clear_spike_counts)) begin
            for (int neuron = 0; neuron < OUTPUT_WIDTH; neuron++) spike_counts[neuron] <= '0;
        end else if (layer_state == LAYER_UPDATE && neuron_spike) begin
            spike_counts[neuron_index] <= spike_counts[neuron_index] + 1'b1;
        end
    end

    // ---------------- Outputs ----------------
    //! Output registers: busy, done pulse and the spike vector of the last timestep
    always_ff @(posedge i_clk) begin : output_registers
        if (layer_in_reset) begin
            layer_busy_reg       <= 1'b0;
            layer_done_pulse_reg <= 1'b0;
            output_spikes_reg    <= '0;
        end else begin
            layer_busy_reg       <= (layer_next_state != LAYER_IDLE);
            layer_done_pulse_reg <= (layer_state == LAYER_UPDATE) && last_neuron && !i_abort;
            if (layer_state == LAYER_IDLE && layer_next_state == LAYER_START_NEURON) output_spikes_reg <= '0;
            else if (layer_state == LAYER_UPDATE) output_spikes_reg[neuron_index] <= neuron_spike;
        end
    end

    // ---------------- Final assigns ----------------
    for (genvar neuron = 0; neuron < OUTPUT_WIDTH; neuron++) begin : g_pack_spike_counts
        assign o_spike_counts[neuron*16 +: 16] = spike_counts[neuron];
    end
    assign o_layer_busy       = layer_busy_reg;
    assign o_layer_done_pulse = layer_done_pulse_reg;
    assign o_output_spikes    = output_spikes_reg;
endmodule
