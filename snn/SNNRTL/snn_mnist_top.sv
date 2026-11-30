`timescale 1ns/1ps
//! snn_mnist_top - complete single-FPGA MNIST inference (reference design).
//!
//!   784 input spikes -> 128 hidden LIF neurons -> 10 output LIF neurons
//!
//! One inference runs TIMESTEP_COUNT timesteps on a static binary image. Each
//! timestep runs layer 1 on the image, then layer 2 on layer 1's spikes of the
//! SAME timestep, and adds the output spikes to 16-bit class counters. The
//! class with the highest count wins (ties go to the lower class).
//!
//! This is the stand-alone reference. The multi-FPGA fabric uses
//! snn_neuron_core instead, where a layer sees the previous layer's spikes
//! one timestep later (layer-per-timestep pipeline).
//!
//! Network FSM (network_state):
//!   NETWORK_RESET        held while i_rst is high
//!   NETWORK_IDLE         waits for i_inference_start with i_input_valid
//!   NETWORK_CLEAR        asks both layers to clear their membranes
//!   NETWORK_WAIT_CLEAR   waits until both layers are idle again
//!   NETWORK_LAYER1_START / NETWORK_LAYER1_WAIT   runs layer 1
//!   NETWORK_LAYER2_START / NETWORK_LAYER2_WAIT   runs layer 2, counts the class spikes
//!   NETWORK_FINISH       o_inference_done_pulse
//! The wait states have a progress watchdog (WATCHDOG_CYCLES): on expiry both
//! layers are aborted, o_inference_timeout_pulse fires and the FSM returns to idle.
module snn_mnist_top #(
    parameter int    INPUT_WIDTH        = 784,                       //! input pixels (spikes)
    parameter int    HIDDEN_WIDTH       = 128,                       //! hidden neurons
    parameter int    OUTPUT_WIDTH       = 10,                        //! classes
    parameter int    TIMESTEP_COUNT     = 25,                        //! timesteps per inference
    parameter int    BETA_Q15           = 31130,                     //! membrane decay, Q15 (0.95)
    parameter int    THRESHOLD          = 256,                       //! firing threshold (1.0 in Q8)
    parameter int    LAYER1_INPUT_SCALE_Q8 = 13,                     //! layer 1 input scale, Q8 (training scaled pixels by 0.05)
    parameter int    WATCHDOG_CYCLES    = 20000000,                  //! cycles a wait state may go without progress (0 = off)
    parameter        LAYER1_WEIGHT_FILE = "SNNWEIGHTS/layer1_weight.hex",  //! layer 1 weights ($readmemh)
    parameter        LAYER1_BIAS_FILE   = "SNNWEIGHTS/layer1_bias.hex",    //! layer 1 biases
    parameter        LAYER2_WEIGHT_FILE = "SNNWEIGHTS/layer2_weight.hex",  //! layer 2 weights
    parameter        LAYER2_BIAS_FILE   = "SNNWEIGHTS/layer2_bias.hex",    //! layer 2 biases
    localparam int   CLASS_WIDTH        = (OUTPUT_WIDTH > 1) ? $clog2(OUTPUT_WIDTH) : 1   //! class index bits
)(
    // ---------------- I/O ----------------
    input  logic                       i_clk,                        //! clock
    input  logic                       i_rst,                        //! synchronous reset, active high
    input  logic                       i_inference_start,            //! start one inference (needs i_input_valid)
    input  logic                       i_input_valid,                //! i_input_spikes is valid
    input  logic [INPUT_WIDTH-1:0]     i_input_spikes,               //! binary image, sampled at the start
    output logic                       o_inference_busy,             //! 1 = inference running
    output logic                       o_inference_done_pulse,       //! 1-clock pulse: inference finished, results valid
    output logic                       o_inference_timeout_pulse,    //! 1-clock pulse: watchdog aborted the inference
    output logic [CLASS_WIDTH-1:0]     o_predicted_class,            //! class with the highest spike count
    output logic [OUTPUT_WIDTH*16-1:0] o_class_spike_counts,         //! packed 16-bit spike count per class
    input  logic [1:0]                 i_weight_write_layer,         //! runtime weight write: layer 1 or 2
    input  logic                       i_weight_write_enable,        //! runtime weight write strobe
    input  logic [31:0]                i_weight_write_address,       //! weight address (neuron * inputs + input)
    input  logic signed [15:0]         i_weight_write_data,          //! weight value
    input  logic [1:0]                 i_bias_write_layer,           //! runtime bias write: layer 1 or 2
    input  logic                       i_bias_write_enable,          //! runtime bias write strobe
    input  logic [31:0]                i_bias_write_address,         //! bias address (neuron)
    input  logic signed [15:0]         i_bias_write_data             //! bias value
);
    // ---------------- Signals ----------------
    typedef enum logic [3:0] {
        NETWORK_RESET, NETWORK_IDLE, NETWORK_CLEAR, NETWORK_WAIT_CLEAR,
        NETWORK_LAYER1_START, NETWORK_LAYER1_WAIT, NETWORK_LAYER2_START, NETWORK_LAYER2_WAIT,
        NETWORK_FINISH
    } network_state_e;                                               //! network FSM states
    (* fsm_safe_state = "reset_state" *)
    network_state_e network_state = NETWORK_RESET;                   //! network FSM current state
    network_state_e network_next_state;                              //! network FSM next state (combinational)
    logic           network_in_reset;                                //! FSM is in NETWORK_RESET
    logic           network_waiting;                                 //! FSM waits on a layer (watchdog armed)
    logic           watchdog_expired_pulse;                          //! watchdog: a wait state made no progress
    logic           last_timestep;                                   //! the current timestep is the last one

    logic [INPUT_WIDTH-1:0]  image_spikes;                           //! image sampled at inference start
    logic [31:0]             timestep_index;                         //! current timestep
    logic                    layer1_start;                           //! layer 1 timestep start strobe
    logic                    layer1_busy;                            //! layer 1 busy
    logic                    layer1_done_pulse;                      //! layer 1 finished its timestep
    logic [HIDDEN_WIDTH-1:0] layer1_spikes;                          //! layer 1 output spikes
    logic                    layer2_start;                           //! layer 2 timestep start strobe
    logic                    layer2_busy;                            //! layer 2 busy
    logic                    layer2_done_pulse;                      //! layer 2 finished its timestep
    logic [OUTPUT_WIDTH-1:0] layer2_spikes;                          //! layer 2 output spikes (one per class)
    logic                    clear_membranes;                        //! clear both layers' membranes
    logic [15:0]             class_counts [OUTPUT_WIDTH];            //! spike count per class
    logic [CLASS_WIDTH-1:0]  best_class;                             //! class with the highest count (combinational)

    logic                    inference_busy_reg;                     //! output register for o_inference_busy
    logic                    inference_done_pulse_reg;               //! output register for o_inference_done_pulse
    logic                    inference_timeout_pulse_reg;            //! output register for o_inference_timeout_pulse
    logic [CLASS_WIDTH-1:0]  predicted_class_reg;                    //! output register for o_predicted_class

    // ---------------- Assigns ----------------
    assign network_in_reset = (network_state == NETWORK_RESET);
    assign network_waiting  = (network_state == NETWORK_WAIT_CLEAR) || (network_state == NETWORK_LAYER1_WAIT) ||
                              (network_state == NETWORK_LAYER2_WAIT);
    assign last_timestep    = (timestep_index == 32'(TIMESTEP_COUNT - 1));
    assign clear_membranes  = (network_state == NETWORK_CLEAR);
    assign layer1_start     = (network_state == NETWORK_LAYER1_START);
    assign layer2_start     = (network_state == NETWORK_LAYER2_START);

    //! Highest class count, lowest class on a tie (combinational compare chain)
    always_comb begin : best_class_search
        best_class = '0;
        for (int class_index = 1; class_index < OUTPUT_WIDTH; class_index++)
            if (class_counts[class_index] > class_counts[best_class]) best_class = CLASS_WIDTH'(class_index);
    end

    // ---------------- Layers ----------------
    snn_lif_dense_layer #(
        .INPUT_WIDTH(INPUT_WIDTH), .OUTPUT_WIDTH(HIDDEN_WIDTH), .BETA_Q15(BETA_Q15), .THRESHOLD(THRESHOLD),
        .INPUT_SCALE_Q8(LAYER1_INPUT_SCALE_Q8), .WEIGHT_FILE(LAYER1_WEIGHT_FILE), .BIAS_FILE(LAYER1_BIAS_FILE)
    ) u_layer1 (
        .i_clk                  (i_clk),
        .i_rst                  (i_rst),
        .i_abort                (watchdog_expired_pulse),
        .i_timestep_start       (layer1_start),
        .i_input_valid          (1'b1),
        .i_input_spikes         (image_spikes),
        .i_clear_spike_counts   (1'b0),
        .i_clear_membranes      (clear_membranes),
        .i_weight_write_enable  (i_weight_write_enable && i_weight_write_layer == 2'd1),
        .i_weight_write_address (i_weight_write_address),
        .i_weight_write_data    (i_weight_write_data),
        .i_bias_write_enable    (i_bias_write_enable && i_bias_write_layer == 2'd1),
        .i_bias_write_address   (i_bias_write_address),
        .i_bias_write_data      (i_bias_write_data),
        .o_layer_busy           (layer1_busy),
        .o_layer_done_pulse     (layer1_done_pulse),
        .o_output_spikes        (layer1_spikes),
        .o_spike_counts         ()
    );

    snn_lif_dense_layer #(
        .INPUT_WIDTH(HIDDEN_WIDTH), .OUTPUT_WIDTH(OUTPUT_WIDTH), .BETA_Q15(BETA_Q15), .THRESHOLD(THRESHOLD),
        .INPUT_SCALE_Q8(256), .WEIGHT_FILE(LAYER2_WEIGHT_FILE), .BIAS_FILE(LAYER2_BIAS_FILE)
    ) u_layer2 (
        .i_clk                  (i_clk),
        .i_rst                  (i_rst),
        .i_abort                (watchdog_expired_pulse),
        .i_timestep_start       (layer2_start),
        .i_input_valid          (1'b1),
        .i_input_spikes         (layer1_spikes),
        .i_clear_spike_counts   (1'b0),
        .i_clear_membranes      (clear_membranes),
        .i_weight_write_enable  (i_weight_write_enable && i_weight_write_layer == 2'd2),
        .i_weight_write_address (i_weight_write_address),
        .i_weight_write_data    (i_weight_write_data),
        .i_bias_write_enable    (i_bias_write_enable && i_bias_write_layer == 2'd2),
        .i_bias_write_address   (i_bias_write_address),
        .i_bias_write_data      (i_bias_write_data),
        .o_layer_busy           (layer2_busy),
        .o_layer_done_pulse     (layer2_done_pulse),
        .o_output_spikes        (layer2_spikes),
        .o_spike_counts         ()
    );

    snn_progress_watchdog #(.COUNT_WIDTH(32)) u_watchdog (
        .i_clk           (i_clk),
        .i_rst           (i_rst),
        .i_limit_cycles  (32'(WATCHDOG_CYCLES)),
        .i_arm           (network_waiting),
        .i_progress      (layer1_done_pulse || layer2_done_pulse || network_next_state != network_state),
        .o_expired_pulse (watchdog_expired_pulse)
    );

    // ---------------- FSM: network ----------------
    //! Next-state logic: stay by default; reset has priority, then the watchdog, then the transitions
    always_comb begin : network_next_state_logic
        network_next_state = network_state;
        if (i_rst) network_next_state = NETWORK_RESET;
        else if (watchdog_expired_pulse) network_next_state = NETWORK_IDLE;
        else case (network_state)
            NETWORK_RESET:        network_next_state = NETWORK_IDLE;
            NETWORK_IDLE:         if (i_inference_start && i_input_valid) network_next_state = NETWORK_CLEAR;
            NETWORK_CLEAR:        network_next_state = NETWORK_WAIT_CLEAR;
            NETWORK_WAIT_CLEAR:   if (!layer1_busy && !layer2_busy) network_next_state = NETWORK_LAYER1_START;
            NETWORK_LAYER1_START: network_next_state = NETWORK_LAYER1_WAIT;
            NETWORK_LAYER1_WAIT:  if (layer1_done_pulse) network_next_state = NETWORK_LAYER2_START;
            NETWORK_LAYER2_START: network_next_state = NETWORK_LAYER2_WAIT;
            NETWORK_LAYER2_WAIT:  if (layer2_done_pulse) begin
                                      if (last_timestep) network_next_state = NETWORK_FINISH;
                                      else               network_next_state = NETWORK_LAYER1_START;
                                  end
            NETWORK_FINISH:       network_next_state = NETWORK_IDLE;
            default:              network_next_state = NETWORK_RESET;   // self-healing
        endcase
    end

    //! Network state register (no reset branch: reset is a state)
    always_ff @(posedge i_clk) begin : network_state_register
        network_state <= network_next_state;
    end

    // ---------------- State outputs: image and timestep ----------------
    //! Samples the image at the start and counts the timesteps
    always_ff @(posedge i_clk) begin : image_and_timestep
        if (network_in_reset) begin
            image_spikes   <= '0;
            timestep_index <= '0;
        end else begin
            if (network_state == NETWORK_IDLE && network_next_state == NETWORK_CLEAR) begin
                image_spikes   <= i_input_spikes;
                timestep_index <= '0;
            end else if (network_state == NETWORK_LAYER2_WAIT && layer2_done_pulse && !last_timestep) begin
                timestep_index <= timestep_index + 1'b1;
            end
        end
    end

    // ---------------- State outputs: class counters ----------------
    //! Adds every output spike to its class counter; cleared at inference start
    always_ff @(posedge i_clk) begin : class_counters
        for (int class_index = 0; class_index < OUTPUT_WIDTH; class_index++) begin
            if (network_in_reset || (network_state == NETWORK_IDLE && network_next_state == NETWORK_CLEAR))
                class_counts[class_index] <= '0;
            else if (network_state == NETWORK_LAYER2_WAIT && layer2_done_pulse && layer2_spikes[class_index])
                class_counts[class_index] <= class_counts[class_index] + 1'b1;
        end
    end

    // ---------------- Outputs ----------------
    //! Output registers: status pulses and the prediction
    always_ff @(posedge i_clk) begin : output_registers
        if (network_in_reset) begin
            inference_busy_reg          <= 1'b0;
            inference_done_pulse_reg    <= 1'b0;
            inference_timeout_pulse_reg <= 1'b0;
            predicted_class_reg         <= '0;
        end else begin
            inference_busy_reg          <= (network_next_state != NETWORK_IDLE);
            inference_done_pulse_reg    <= (network_state == NETWORK_FINISH);
            inference_timeout_pulse_reg <= watchdog_expired_pulse;
            predicted_class_reg         <= best_class;
        end
    end

    // ---------------- Final assigns ----------------
    for (genvar class_index = 0; class_index < OUTPUT_WIDTH; class_index++) begin : g_pack_class_counts
        assign o_class_spike_counts[class_index*16 +: 16] = class_counts[class_index];
    end
    assign o_inference_busy          = inference_busy_reg;
    assign o_inference_done_pulse    = inference_done_pulse_reg;
    assign o_inference_timeout_pulse = inference_timeout_pulse_reg;
    assign o_predicted_class         = predicted_class_reg;
endmodule
