// ---------------------------------------------------------------------------
// snn_progress_watchdog - "no progress for N cycles" detector
// ---------------------------------------------------------------------------
//! Progress watchdog for one FSM wait condition.
//!
//! - arm          : the FSM is waiting for something outside its control
//! - progress     : progress happened (a handshake, an event)
//! - expired_pulse: 1-cycle pulse after limit_cycles consecutive armed cycles
//!                  without progress. The counter restarts, so a still-stuck
//!                  FSM gets another pulse every limit_cycles cycles.
//! - limit_cycles : 0 disables the watchdog
//!
//! Every FSM state that can wait on another block, a link or software has one
//! of these. On expiry the FSM takes a defined recovery action (abort the
//! frame, retry, report an error) instead of hanging.
//!
//! FSM: WATCHDOG_RESET (count cleared, no pulse; held while rst is high)
//!      -> WATCHDOG_RUN (counting as above).
`timescale 1ns/1ps
module snn_progress_watchdog #(
    parameter int COUNT_WIDTH = 24                     //! width of the limit and of the cycle counter
)(
    // ---------------- I/O ----------------
    input  logic                   i_clk,                //! system clock
    input  logic                   i_rst,                //! synchronous reset, active high
    input  logic [COUNT_WIDTH-1:0] i_limit_cycles,       //! armed cycles without progress before expiry (0 = disabled)
    input  logic                   i_arm,                //! 1 = the FSM is waiting on something external
    input  logic                   i_progress,           //! 1 = progress this cycle, restarts the count
    output logic                   o_expired_pulse       //! 1-cycle pulse: limit_cycles armed cycles without progress
);
    // ---------------- Signals ----------------
    typedef enum logic {WATCHDOG_RESET, WATCHDOG_RUN} watchdog_state_e;   //! watchdog FSM states
    (* fsm_safe_state = "reset_state" *)
    watchdog_state_e        watchdog_state = WATCHDOG_RESET;   //! watchdog FSM current state
    watchdog_state_e        watchdog_next_state;       //! watchdog FSM next state (combinational)
    logic                   in_reset;                  //! FSM is in WATCHDOG_RESET
    logic [COUNT_WIDTH-1:0] idle_count;                //! consecutive armed cycles without progress
    logic                   count_restart;             //! not armed, progress, or disabled: restart the count
    logic                   limit_reached;             //! the count reaches the limit this cycle
    logic                   expired_pulse_reg;         //! output register for expired_pulse

    // ---------------- Assigns ----------------
    assign count_restart = !i_arm || i_progress || i_limit_cycles == '0;
    assign limit_reached = idle_count >= i_limit_cycles - 1'b1;
    assign in_reset      = (watchdog_state == WATCHDOG_RESET);

    // ---------------- FSM: watchdog ----------------
    //! Next-state logic: stay by default; reset has priority, then the transitions
    always_comb begin : watchdog_next_state_logic
        watchdog_next_state = watchdog_state;
        if (i_rst) watchdog_next_state = WATCHDOG_RESET;
        else case (watchdog_state)
            WATCHDOG_RESET: watchdog_next_state = WATCHDOG_RUN;
            WATCHDOG_RUN:   watchdog_next_state = WATCHDOG_RUN;
            default:        watchdog_next_state = WATCHDOG_RESET;   // self-healing
        endcase
    end

    //! Watchdog state register
    always_ff @(posedge i_clk) begin : watchdog_state_register
        watchdog_state <= watchdog_next_state;
    end

    // ---------------- State outputs: idle counter ----------------
    //! Counts armed cycles without progress; restarts on progress, disarm, or expiry; cleared in WATCHDOG_RESET
    always_ff @(posedge i_clk) begin : idle_counter
        if (in_reset)           idle_count <= '0;
        else if (count_restart) idle_count <= '0;
        else if (limit_reached) idle_count <= '0;
        else                    idle_count <= idle_count + 1'b1;
    end

    // ---------------- Outputs ----------------
    //! Output register: expiry pulse in the cycle after the limit is reached; low in WATCHDOG_RESET
    always_ff @(posedge i_clk) begin : output_registers
        if (in_reset) expired_pulse_reg <= 1'b0;
        else          expired_pulse_reg <= !count_restart && limit_reached;
    end

    // ---------------- Final assigns ----------------
    assign o_expired_pulse = expired_pulse_reg;
endmodule
