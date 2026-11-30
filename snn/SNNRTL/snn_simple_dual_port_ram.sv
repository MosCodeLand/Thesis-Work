`timescale 1ns/1ps
//! snn_simple_dual_port_ram - one write port, one registered read port (infers block RAM).
//!
//! Read latency is one clock: o_read_data shows mem[i_read_address] from the
//! clock edge where i_read_enable was high, and holds it until the next read.
//! A read and a write of the same address in the same clock return the OLD
//! data (read-first). Callers that need the new value forward it themselves.
//!
//! RAM contents have no reset (block RAM cannot be cleared in one clock); the
//! owning FSM clears them by sweeping when it needs to. INIT_FILE, if given,
//! loads the power-up contents with $readmemh (also used by synthesis).
module snn_simple_dual_port_ram #(
    parameter int    DATA_WIDTH = 16,                          //! bits per word
    parameter int    DEPTH      = 1024,                        //! words
    parameter        INIT_FILE  = "",                          //! $readmemh file for the power-up contents ("" = all zero)
    localparam int   ADDRESS_WIDTH = (DEPTH > 1) ? $clog2(DEPTH) : 1   //! address bits
)(
    // ---------------- I/O ----------------
    input  logic                     i_clk,                    //! clock for both ports
    input  logic                     i_write_enable,           //! write i_write_data to i_write_address this clock
    input  logic [ADDRESS_WIDTH-1:0] i_write_address,          //! write word address
    input  logic [DATA_WIDTH-1:0]    i_write_data,             //! write data
    input  logic                     i_read_enable,            //! read i_read_address this clock (data next clock)
    input  logic [ADDRESS_WIDTH-1:0] i_read_address,           //! read word address
    output logic [DATA_WIDTH-1:0]    o_read_data               //! read data, one clock after i_read_enable
);
    // ---------------- Signals ----------------
    (* ram_style = "block" *)
    logic [DATA_WIDTH-1:0] memory [DEPTH];                     //! storage
    logic [DATA_WIDTH-1:0] read_data_reg = '0;                 //! output register for o_read_data

    //! Power-up contents (block RAM powers up as zero, so the zero loop is for simulation only)
    initial begin : load_initial_contents
        if (INIT_FILE != "") $readmemh(INIT_FILE, memory);
`ifndef SYNTHESIS
        else for (int address = 0; address < DEPTH; address++) memory[address] = '0;
`endif
    end

    // ---------------- Ports ----------------
    //! Write port
    always_ff @(posedge i_clk) begin : write_port
        if (i_write_enable) memory[i_write_address] <= i_write_data;
    end

    //! Read port (read-first)
    always_ff @(posedge i_clk) begin : read_port
        if (i_read_enable) read_data_reg <= memory[i_read_address];
    end

    // ---------------- Final assigns ----------------
    assign o_read_data = read_data_reg;
endmodule
