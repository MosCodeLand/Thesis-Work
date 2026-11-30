`timescale 1ns/1ps
//! pmod_cable_model - straight 2x6 Pmod cable (pin n <-> pin n) between two boards, for simulation.
//! Each wire has its own delay (D0 + 0.15 ns per pin); a pin nobody drives reads 0 (the
//! FPGA pull-downs). i_ok = 0 unplugs the cable. o_contention flags both ends driving one wire.
module pmod_cable_model #(
    parameter real D0 = 0.3                   //! delay of pin 0, ns
)(
    input  logic       i_ok,                  //! cable plugged in
    input  logic [7:0] i_xo,                  //! end X: pad output values
    input  logic [7:0] i_xoe,                 //! end X: pad output enables
    input  logic [7:0] i_yo,                  //! end Y: pad output values
    input  logic [7:0] i_yoe,                 //! end Y: pad output enables
    output logic [7:0] o_xi,                  //! end X: pad input values
    output logic [7:0] o_yi,                  //! end Y: pad input values
    output logic       o_contention           //! both ends drive the same wire
);
    logic [7:0] x2y;                          //! X -> Y wires after the delay
    logic [7:0] y2x;                          //! Y -> X wires after the delay
    for (genvar pin = 0; pin < 8; pin++) begin : g_wire
        assign #(D0 + 0.15 * pin) x2y[pin] = (i_xoe[pin] & i_ok) ? i_xo[pin] : 1'b0;
        assign #(D0 + 0.15 * pin) y2x[pin] = (i_yoe[pin] & i_ok) ? i_yo[pin] : 1'b0;
        assign o_xi[pin] = i_xoe[pin] ? i_xo[pin] : y2x[pin];     // pull-downs when nobody drives
        assign o_yi[pin] = i_yoe[pin] ? i_yo[pin] : x2y[pin];
    end
    assign o_contention = i_ok & |(i_xoe & i_yoe);
endmodule
