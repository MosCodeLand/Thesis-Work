`timescale 1ns/1ps
//! snn_lif_neuron - one Leaky Integrate-and-Fire update (combinational, stateless).
//!
//!   decayed   = (i_membrane * i_beta_q15) >>> 15        (beta 31130 = 0.95)
//!   candidate = decayed + i_weighted_input
//!   o_spike   = candidate >= i_threshold
//!   o_membrane = o_spike ? candidate - i_threshold : candidate   (reset by subtraction)
//!
//! All values are signed fixed point with the same scaling as the membrane
//! (Q8 in the MNIST network: threshold 256 = 1.0). The caller owns the
//! membrane storage and decides when the result is written back.
//!
//! Combinational on purpose: it is the arithmetic stage inside the callers'
//! pipelines (snn_lif_dense_layer, snn_neuron_updater), which register the result.
module snn_lif_neuron #(
    parameter int ACCUMULATOR_WIDTH = 32                            //! membrane / input width, bits
)(
    // ---------------- I/O ----------------
    input  logic signed [ACCUMULATOR_WIDTH-1:0] i_membrane,         //! membrane before this timestep
    input  logic signed [ACCUMULATOR_WIDTH-1:0] i_weighted_input,   //! total input current for this timestep (bias included)
    input  logic        [15:0]                  i_beta_q15,         //! decay factor, unsigned Q15 (32768 = 1.0)
    input  logic signed [ACCUMULATOR_WIDTH-1:0] i_threshold,        //! firing threshold
    output logic signed [ACCUMULATOR_WIDTH-1:0] o_membrane,         //! membrane after this timestep
    output logic                                o_spike             //! 1 = the neuron fires this timestep
);
    // ---------------- Signals ----------------
    logic signed [ACCUMULATOR_WIDTH+16:0]  decay_product;           //! membrane * beta, full width
    logic signed [ACCUMULATOR_WIDTH+16:0]  decay_shifted;           //! decay_product >>> 15
    logic signed [ACCUMULATOR_WIDTH-1:0]   decayed_membrane;        //! decayed membrane, membrane width
    logic signed [ACCUMULATOR_WIDTH-1:0]   candidate_membrane;      //! decayed membrane + input

    // ---------------- Assigns ----------------
    assign decay_product      = i_membrane * $signed({1'b0, i_beta_q15});
    assign decay_shifted      = decay_product >>> 15;
    assign decayed_membrane   = decay_shifted[ACCUMULATOR_WIDTH-1:0];
    assign candidate_membrane = decayed_membrane + i_weighted_input;

    // ---------------- Final assigns ----------------
    assign o_spike    = (candidate_membrane >= i_threshold);
    assign o_membrane = o_spike ? candidate_membrane - i_threshold : candidate_membrane;
endmodule
