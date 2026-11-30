// ---------------------------------------------------------------------------
// snn_axi_lite_slave - AXI4-Lite slave front end
// ---------------------------------------------------------------------------
//! Generic AXI4-Lite slave front end (two small self-healing FSMs).
//!
//! Turns AXI4-Lite into a simple register bus:
//! - write: register_write_pulse with register_write_index (word index),
//!   register_write_data and register_write_strobe
//! - read : the parent drives register_read_data combinationally from
//!   register_read_index; it is captured on the AR handshake. Reads have no
//!   side effects.
//!
//! Both FSMs start in a RESET state (WRITE_RESET / READ_RESET) and sit there
//! while rst is high; all outputs are idle there (no READY, no VALID).
//!
//! Write FSM:
//!   WRITE_RESET -> WRITE_IDLE
//!   WRITE_IDLE -> (AW only) WRITE_GOT_ADDR -> WRITE_EXECUTE
//!              -> (W only)  WRITE_GOT_DATA -> WRITE_EXECUTE
//!              -> (both)                      WRITE_EXECUTE
//!   WRITE_EXECUTE -> WRITE_RESPONSE -> WRITE_IDLE on BREADY
//!   WRITE_EXECUTE is the cycle the write is applied (register_write_pulse).
//!   BVALID only rises after it, so a read issued after the write response
//!   always sees the new value (and anything derived from it one cycle later).
//! Read FSM: READ_RESET -> READ_IDLE; READ_IDLE -> READ_RESPONSE -> READ_IDLE on RREADY
//!
//! No watchdog on the response states on purpose: AXI forbids a slave from
//! withdrawing BVALID/RVALID, and the Zynq interconnect always accepts
//! responses. Illegal encodings go to the RESET state.
//!
//! All AXI handshake outputs are flip-flops loaded from the next state, so
//! they equal a decode of the current state (AWREADY/WREADY/ARREADY are low
//! in the RESET states, so no handshake can happen during reset).
`timescale 1ns/1ps
module snn_axi_lite_slave #(
    parameter int ADDR_WIDTH = 8                               //! byte address width
)(
    // ---------------- I/O ----------------
    input  logic                  i_clk,                         //! system clock
    input  logic                  i_rst,                         //! synchronous reset, active high
    // AXI4-Lite write address channel
    input  logic [ADDR_WIDTH-1:0] i_s_axi_awaddr,                //! write byte address
    input  logic                  i_s_axi_awvalid,               //! write address valid
    output logic                  o_s_axi_awready,               //! write address ready
    // AXI4-Lite write data channel
    input  logic [31:0]           i_s_axi_wdata,                 //! write data
    input  logic [3:0]            i_s_axi_wstrb,                 //! write byte strobes
    input  logic                  i_s_axi_wvalid,                //! write data valid
    output logic                  o_s_axi_wready,                //! write data ready
    // AXI4-Lite write response channel
    output logic [1:0]            o_s_axi_bresp,                 //! write response, always OKAY
    output logic                  o_s_axi_bvalid,                //! write response valid (after the write is applied)
    input  logic                  i_s_axi_bready,                //! write response ready
    // AXI4-Lite read address channel
    input  logic [ADDR_WIDTH-1:0] i_s_axi_araddr,                //! read byte address
    input  logic                  i_s_axi_arvalid,               //! read address valid
    output logic                  o_s_axi_arready,               //! read address ready
    // AXI4-Lite read data channel
    output logic [31:0]           o_s_axi_rdata,                 //! read data
    output logic [1:0]            o_s_axi_rresp,                 //! read response, always OKAY
    output logic                  o_s_axi_rvalid,                //! read data valid
    input  logic                  i_s_axi_rready,                //! read data ready
    // register bus
    output logic                  o_register_write_pulse,        //! 1-cycle pulse: apply the write
    output logic [ADDR_WIDTH-3:0] o_register_write_index,        //! 32-bit word index of the write
    output logic [31:0]           o_register_write_data,         //! write data
    output logic [3:0]            o_register_write_strobe,       //! write byte enables
    output logic [ADDR_WIDTH-3:0] o_register_read_index,         //! 32-bit word index of the read (= s_axi_araddr word)
    input  logic [31:0]           i_register_read_data           //! read data for register_read_index (combinational in the parent)
);
    // ---------------- Signals ----------------
    typedef enum logic [2:0] {
        WRITE_RESET,                                           //! reset: held while rst is high, no handshakes
        WRITE_IDLE,                                            //! waiting for AW and/or W
        WRITE_GOT_ADDR,                                        //! AW taken, waiting for W
        WRITE_GOT_DATA,                                        //! W taken, waiting for AW
        WRITE_EXECUTE,                                         //! the write is applied this cycle
        WRITE_RESPONSE                                         //! BVALID, waiting for BREADY
    } write_state_e;                                           //! write FSM states
    typedef enum logic [1:0] {
        READ_RESET,                                            //! reset: held while rst is high, no handshakes
        READ_IDLE,                                             //! waiting for AR
        READ_RESPONSE                                          //! RVALID, waiting for RREADY
    } read_state_e;                                            //! read FSM states

    (* fsm_safe_state = "reset_state" *)
    write_state_e write_state = WRITE_RESET;                   //! write FSM current state
    write_state_e write_next_state;                            //! write FSM next state (combinational)
    (* fsm_safe_state = "reset_state" *)
    read_state_e  read_state = READ_RESET;                     //! read FSM current state
    read_state_e  read_next_state;                             //! read FSM next state (combinational)

    logic                  write_in_reset;                     //! write FSM is in WRITE_RESET
    logic                  read_in_reset;                      //! read FSM is in READ_RESET
    logic                  write_addr_handshake;               //! AW handshake this cycle
    logic                  write_data_handshake;               //! W handshake this cycle
    logic                  awready_reg;                        //! output register for s_axi_awready
    logic                  wready_reg;                         //! output register for s_axi_wready
    logic                  bvalid_reg;                         //! output register for s_axi_bvalid
    logic                  arready_reg;                        //! output register for s_axi_arready
    logic                  rvalid_reg;                         //! output register for s_axi_rvalid
    logic [31:0]           rdata_reg;                          //! output register for s_axi_rdata
    logic                  register_write_pulse_reg;           //! output register for register_write_pulse
    logic [ADDR_WIDTH-3:0] register_write_index_reg;           //! output register for register_write_index
    logic [31:0]           register_write_data_reg;            //! output register for register_write_data
    logic [3:0]            register_write_strobe_reg;          //! output register for register_write_strobe

    // ---------------- Assigns ----------------
    assign write_in_reset       = (write_state == WRITE_RESET);
    assign read_in_reset        = (read_state  == READ_RESET);
    assign write_addr_handshake = i_s_axi_awvalid & awready_reg;
    assign write_data_handshake = i_s_axi_wvalid  & wready_reg;

    // ---------------- FSM: write ----------------
    //! Next-state logic: stay by default; reset has priority, then the transitions
    always_comb begin : write_next_state_logic
        write_next_state = write_state;
        if (i_rst) write_next_state = WRITE_RESET;
        else case (write_state)
            WRITE_RESET:                              write_next_state = WRITE_IDLE;
            WRITE_IDLE: begin
                if (write_addr_handshake && write_data_handshake) write_next_state = WRITE_EXECUTE;
                else if (write_addr_handshake)                    write_next_state = WRITE_GOT_ADDR;
                else if (write_data_handshake)                    write_next_state = WRITE_GOT_DATA;
            end
            WRITE_GOT_ADDR: if (write_data_handshake) write_next_state = WRITE_EXECUTE;
            WRITE_GOT_DATA: if (write_addr_handshake) write_next_state = WRITE_EXECUTE;
            WRITE_EXECUTE:                            write_next_state = WRITE_RESPONSE;
            WRITE_RESPONSE: if (i_s_axi_bready)         write_next_state = WRITE_IDLE;
            default:                                  write_next_state = WRITE_RESET;  // self-healing
        endcase
    end

    //! Write FSM state register
    always_ff @(posedge i_clk) begin : write_state_register
        write_state <= write_next_state;
    end

    // ---------------- FSM: read ----------------
    //! Next-state logic: stay by default; reset has priority, then the transitions
    always_comb begin : read_next_state_logic
        read_next_state = read_state;
        if (i_rst) read_next_state = READ_RESET;
        else case (read_state)
            READ_RESET:                       read_next_state = READ_IDLE;
            READ_IDLE:     if (i_s_axi_arvalid) read_next_state = READ_RESPONSE;   // ARREADY is high in READ_IDLE
            READ_RESPONSE: if (i_s_axi_rready)  read_next_state = READ_IDLE;
            default:                          read_next_state = READ_RESET;      // self-healing
        endcase
    end

    //! Read FSM state register
    always_ff @(posedge i_clk) begin : read_state_register
        read_state <= read_next_state;
    end

    // ---------------- Outputs ----------------
    //! Output registers: AXI handshake flags, decoded from the next state
    //! (all low while the next state is a RESET state)
    always_ff @(posedge i_clk) begin : handshake_output_registers
        awready_reg <= (write_next_state == WRITE_IDLE) || (write_next_state == WRITE_GOT_DATA);
        wready_reg  <= (write_next_state == WRITE_IDLE) || (write_next_state == WRITE_GOT_ADDR);
        bvalid_reg  <= (write_next_state == WRITE_RESPONSE);
        arready_reg <= (read_next_state == READ_IDLE);
        rvalid_reg  <= (read_next_state == READ_RESPONSE);
    end

    //! Output registers: register-bus write (address, data, strobes, pulse); cleared in WRITE_RESET
    always_ff @(posedge i_clk) begin : register_write_output_registers
        if (write_in_reset) begin
            register_write_pulse_reg  <= 1'b0;
            register_write_index_reg  <= '0;
            register_write_data_reg   <= '0;
            register_write_strobe_reg <= '0;
        end else begin
            // WRITE_EXECUTE lasts one cycle, so this is a pulse on entry
            register_write_pulse_reg <= (write_state != WRITE_EXECUTE) && (write_next_state == WRITE_EXECUTE);
            if (write_addr_handshake) register_write_index_reg <= i_s_axi_awaddr[ADDR_WIDTH-1:2];
            if (write_data_handshake) begin
                register_write_data_reg   <= i_s_axi_wdata;
                register_write_strobe_reg <= i_s_axi_wstrb;
            end
        end
    end

    //! Output register: read data captured on the AR handshake; cleared in READ_RESET
    always_ff @(posedge i_clk) begin : read_data_output_register
        if (read_in_reset)                                 rdata_reg <= '0;
        else if (read_state == READ_IDLE && i_s_axi_arvalid) rdata_reg <= i_register_read_data;
    end

    // ---------------- Final assigns ----------------
    assign o_s_axi_awready         = awready_reg;
    assign o_s_axi_wready          = wready_reg;
    assign o_s_axi_bvalid          = bvalid_reg;
    assign o_s_axi_bresp           = 2'b00;
    assign o_s_axi_arready         = arready_reg;
    assign o_s_axi_rvalid          = rvalid_reg;
    assign o_s_axi_rdata           = rdata_reg;
    assign o_s_axi_rresp           = 2'b00;
    assign o_register_write_pulse  = register_write_pulse_reg;
    assign o_register_write_index  = register_write_index_reg;
    assign o_register_write_data   = register_write_data_reg;
    assign o_register_write_strobe = register_write_strobe_reg;
    // Combinational on purpose: the parent decodes register_read_data from
    // this index and it is captured on the AR handshake in the same cycle.
    assign o_register_read_index   = i_s_axi_araddr[ADDR_WIDTH-1:2];
endmodule
