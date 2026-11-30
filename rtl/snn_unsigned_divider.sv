// ---------------------------------------------------------------------------
// snn_unsigned_divider - serial unsigned divider
// ---------------------------------------------------------------------------
//! Small serial unsigned divider (restoring), DATA_WIDTH cycles per divide.
//! quotient = dividend / divisor. divisor == 0 returns all ones (saturate)
//! with done_pulse in the cycle after start, without entering DIVIDER_RUN.
//!
//! FSM: DIVIDER_RESET (datapath and outputs cleared; held while rst is high)
//! -> DIVIDER_IDLE -> DIVIDER_RUN (DATA_WIDTH cycles) -> DIVIDER_IDLE with
//! a done pulse. DIVIDER_RUN is bounded by its own bit counter, so no
//! watchdog is needed; an out-of-range counter returns to DIVIDER_IDLE and an
//! illegal state encoding returns to DIVIDER_RESET.
`timescale 1ns/1ps
module snn_unsigned_divider #(
    parameter int DATA_WIDTH = 48                          //! dividend / divisor / quotient width
)(
    // ---------------- I/O ----------------
    input  logic                  i_clk,                     //! system clock
    input  logic                  i_rst,                     //! synchronous reset, active high
    input  logic                  i_start,                   //! start a divide (ignored while busy)
    input  logic [DATA_WIDTH-1:0] i_dividend,                //! dividend, sampled with start
    input  logic [DATA_WIDTH-1:0] i_divisor,                 //! divisor, sampled with start
    output logic                  o_busy,                    //! 1 while a divide is running
    output logic                  o_done_pulse,              //! 1-cycle pulse, quotient valid from here
    output logic [DATA_WIDTH-1:0] o_quotient                 //! result, held until the next start
);
    // ---------------- Signals ----------------
    localparam int COUNT_WIDTH = $clog2(DATA_WIDTH + 1);   //! width of the bit counter

    typedef enum logic [1:0] {DIVIDER_RESET, DIVIDER_IDLE, DIVIDER_RUN} divider_state_e;   //! divider FSM states (RESET = 0)
    (* fsm_safe_state = "reset_state" *)
    divider_state_e divider_state = DIVIDER_RESET;         //! current state
    divider_state_e divider_next_state;                    //! next state (combinational)
    logic                   in_reset;                      //! FSM is in DIVIDER_RESET: clear datapath and outputs

    logic [DATA_WIDTH:0]    remainder;                     //! partial remainder
    logic [DATA_WIDTH-1:0]  dividend_shift;                //! dividend, shifted out MSB first
    logic [DATA_WIDTH-1:0]  divisor_latched;               //! divisor captured at start
    logic [COUNT_WIDTH-1:0] bit_count;                     //! quotient bits still to produce
    logic [DATA_WIDTH:0]    remainder_shifted;             //! remainder with the next dividend bit shifted in
    logic                   subtract;                      //! remainder_shifted >= divisor: quotient bit = 1
    logic                   start_by_zero;                 //! start with divisor 0: saturate immediately
    logic                   start_divide;                  //! start with a non-zero divisor: run the divide
    logic                   run_finished;                  //! last bit this cycle, or counter corrupted
    logic                   busy_reg;                      //! output register for busy
    logic                   done_pulse_reg;                //! output register for done_pulse
    logic [DATA_WIDTH-1:0]  quotient_reg;                  //! output register for quotient (shift register while running)

    // ---------------- Assigns ----------------
    assign in_reset          = (divider_state == DIVIDER_RESET);
    assign remainder_shifted = {remainder[DATA_WIDTH-1:0], dividend_shift[DATA_WIDTH-1]};
    assign subtract          = (remainder_shifted >= {1'b0, divisor_latched});
    assign start_by_zero     = (divider_state == DIVIDER_IDLE) && i_start && (i_divisor == '0);
    assign start_divide      = (divider_state == DIVIDER_IDLE) && i_start && (i_divisor != '0);
    assign run_finished      = (bit_count == 1) || (bit_count > COUNT_WIDTH'(DATA_WIDTH));

    // ---------------- FSM: divider ----------------
    //! Next-state logic: stay by default; reset has priority, then the transitions
    always_comb begin : divider_next_state_logic
        divider_next_state = divider_state;
        if (i_rst) divider_next_state = DIVIDER_RESET;
        else case (divider_state)
            DIVIDER_RESET:                  divider_next_state = DIVIDER_IDLE;    // leave reset once rst is low
            DIVIDER_IDLE: if (start_divide) divider_next_state = DIVIDER_RUN;
            DIVIDER_RUN:  if (run_finished) divider_next_state = DIVIDER_IDLE;
            default:                        divider_next_state = DIVIDER_RESET;   // self-healing
        endcase
    end

    //! State register
    always_ff @(posedge i_clk) begin : divider_state_register
        divider_state <= divider_next_state;
    end

    // ---------------- State outputs: datapath ----------------
    //! Clears in DIVIDER_RESET; loads the operands on start, then one restoring step per DIVIDER_RUN cycle
    always_ff @(posedge i_clk) begin : divide_datapath
        if (in_reset) begin
            remainder       <= '0;
            dividend_shift  <= '0;
            divisor_latched <= '0;
            bit_count       <= '0;
        end else if (start_divide) begin
            remainder       <= '0;
            dividend_shift  <= i_dividend;
            divisor_latched <= i_divisor;
            bit_count       <= COUNT_WIDTH'(DATA_WIDTH);
        end else if (divider_state == DIVIDER_RUN) begin
            dividend_shift <= dividend_shift << 1;
            remainder      <= subtract ? remainder_shifted - {1'b0, divisor_latched} : remainder_shifted;
            bit_count      <= bit_count - 1'b1;
        end
    end

    // ---------------- Outputs ----------------
    //! Output registers: busy, done pulse, quotient (all cleared in DIVIDER_RESET)
    always_ff @(posedge i_clk) begin : output_registers
        if (in_reset) begin
            busy_reg       <= 1'b0;
            done_pulse_reg <= 1'b0;
            quotient_reg   <= '0;
        end else begin
            busy_reg       <= (divider_next_state == DIVIDER_RUN);
            done_pulse_reg <= start_by_zero || ((divider_state == DIVIDER_RUN) && run_finished);
            if (start_by_zero)                     quotient_reg <= '1;
            else if (start_divide)                 quotient_reg <= '0;
            else if (divider_state == DIVIDER_RUN) quotient_reg <= {quotient_reg[DATA_WIDTH-2:0], subtract};
        end
    end

    // ---------------- Final assigns ----------------
    assign o_busy       = busy_reg;
    assign o_done_pulse = done_pulse_reg;
    assign o_quotient   = quotient_reg;
endmodule
