// ---------------------------------------------------------------------------
// snn_reset_synchroniser - brings a reset level into a clock domain
// ---------------------------------------------------------------------------
//! Fully synchronous reset synchroniser: a shift register of STAGES
//! flip-flops on clk. rst_out follows rst_in STAGES clk edges later, both
//! when it asserts and when it releases, so every flip-flop that uses rst_out
//! sees a clean synchronous reset.
//!
//! - rst_in may come from any clock domain (or a pin). It must stay high for
//!   at least two clk periods, or it may be missed.
//! - The chain powers up all ones (FPGA INIT value and simulation initial
//!   value), so the domain starts in reset even if rst_in is never pulsed,
//!   and a domain whose clock starts late (e.g. a received clock) still gets
//!   STAGES cycles of reset on its first edges.
//! - No reset of its own (it *is* the reset path).
`timescale 1ns/1ps
module snn_reset_synchroniser #(
    parameter int STAGES = 3                                  //! flip-flops in the chain (>= 2)
)(
    // ---------------- I/O ----------------
    input  logic i_clk,                                         //! destination clock
    input  logic i_rst_in,                                      //! reset level, any clock domain, active high
    output logic o_rst_out                                      //! reset synchronous to clk, active high
);
    // ---------------- Signals ----------------
    (* ASYNC_REG = "TRUE" *)
    logic [STAGES-1:0] reset_sync_chain = '1;                 //! synchroniser chain, powers up in reset

    // ---------------- Outputs ----------------
    //! Shifts rst_in through the chain
    always_ff @(posedge i_clk) begin : reset_synchroniser_chain
        reset_sync_chain <= {reset_sync_chain[STAGES-2:0], i_rst_in};
    end

    // ---------------- Final assigns ----------------
    assign o_rst_out = reset_sync_chain[STAGES-1];
endmodule
