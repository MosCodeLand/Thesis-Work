// ---------------------------------------------------------------------------
// snn_pmod_pin_interface - Pmod row roles, clock forwarding, drive guard
// ---------------------------------------------------------------------------
//! Maps one snn_pmod_link_phy (3 data lanes) onto one 8-pin Pmod.
//!
//! **Pin numbering**: pin_*[3:0] = top row (Pmod pins 1-4),
//! pin_*[7:4] = bottom row (Pmod pins 7-10). Each row is {d2, d1, d0, clk}.
//! A standard 2x6 Pmod cable connects pin n to pin n, so the two ends must
//! drive opposite rows:
//! - role 0: drives the top row, listens on the bottom row
//! - role 1: drives the bottom row, listens on the top row
//!
//! snn_node_top_aup_zu3 gives link B role 0 and link A role 1 (cable B -> next
//! board's A works with no settings); a slide switch can invert either.
//!
//! **Drive guard FSM** (never two drivers on one wire):
//! - GUARD_RESET: outputs off, activity detection cleared; held while the
//!   synchronised rst is high, then GUARD_LISTEN.
//! - GUARD_LISTEN: outputs off. Role 1 starts driving once it sees activity
//!   on its listen row (the peer is a role-0 end). Role 0 starts driving after
//!   one quiet window on its own drive row.
//! - GUARD_CONFLICT: someone else is already driving our drive row (both ends
//!   have the same role): stay off until it goes quiet.
//! - GUARD_DRIVE: outputs on.
//!
//! Two role-1 ends: neither drives (safe, link stays down). Two role-0 ends
//! powered at different times: the second one sees the first and stays off.
//! A role change (switch flipped) goes back to GUARD_LISTEN. An illegal state
//! encoding returns to GUARD_RESET at once (outputs off).
//!
//! **Reset**: fully synchronous; rst (any clock domain) is brought into
//! user_clk by an snn_reset_synchroniser.
//!
//! **Synthesis**: the forwarded clock is an ODDRE1 (D1=0, D2=1 => ~user_clk),
//! the received clock goes through a BUFGMUX_CTRL selecting the listen row's
//! clock pin. Use pull-downs on all Pmod pins (see constraints/aup_zu3_pmod.xdc).
//! Top level pads: pad = pin_output_enable ? pin_out : 1'bz; pin_in = pad.
`timescale 1ns/1ps
module snn_pmod_pin_interface #(
    parameter int ACTIVITY_WINDOW_CYCLES = 256,   //! activity measurement window, user_clk cycles
    parameter int ACTIVITY_MIN_TOGGLES   = 16     //! toggles of d0 per window that count as "row driven"
)(
    // ---------------- I/O ----------------
    input  logic       i_rst,                       //! reset level, any clock domain, active high
    input  logic       i_user_clk,                  //! local link clock (the PHY's user_clk)
    input  logic       i_role,                      //! 0 = drive the top row, 1 = drive the bottom row
    // PHY side
    input  logic [2:0] i_phy_tx_data,               //! PHY TX data lanes (pin_tx_data)
    output logic       o_phy_rx_clk,                //! forwarded clock from the listen row (to pin_rx_clk)
    output logic [2:0] o_phy_rx_data,               //! data lanes from the listen row (to pin_rx_data)
    // pads
    input  logic [7:0] i_pin_in,                    //! Pmod pad inputs
    output logic [7:0] o_pin_out,                   //! Pmod pad output values (drive row only)
    output logic [7:0] o_pin_output_enable,         //! Pmod pad output enables (drive row, only while driving)
    // status
    output logic       o_driving,                   //! the drive row is enabled (GUARD_DRIVE)
    output logic       o_role_conflict              //! our drive row is driven by someone else (GUARD_CONFLICT)
);
    // ---------------- Signals ----------------
    logic        user_rst;                        //! rst synchronised into user_clk, active high
    logic        forwarded_clk;                   //! ~user_clk, sent on the drive row's clock pin
    logic        active_role;                     //! role, registered (a change restarts the guard)
    logic        role_change;                     //! role input differs from active_role this cycle
    logic [3:0]  tx_row;                          //! {d2, d1, d0, clk} for our drive row
    logic [3:0]  rx_row;                          //! {d2, d1, d0, clk} from our listen row

    // activity detection on d0 of each row (scrambled data toggles ~50 % of samples)
    logic [1:0]  drive_row_sample_sync;           //! d0 of our drive row, synchronised to user_clk
    logic [1:0]  listen_row_sample_sync;          //! d0 of our listen row, synchronised to user_clk
    logic        drive_row_sample_previous;       //! previous synchronised drive-row sample
    logic        listen_row_sample_previous;      //! previous synchronised listen-row sample
    logic [15:0] window_count;                    //! cycles in the current activity window
    logic [15:0] drive_row_toggle_count;          //! drive-row d0 toggles in the current window
    logic [15:0] listen_row_toggle_count;         //! listen-row d0 toggles in the current window
    logic        window_end_pulse;                //! 1-cycle pulse: an activity window just ended
    logic        drive_row_active;                //! someone drove our drive row in the last window
    logic        listen_row_active;               //! someone drove our listen row in the last window

    // drive guard FSM
    typedef enum logic [2:0] {GUARD_RESET, GUARD_LISTEN, GUARD_DRIVE, GUARD_CONFLICT} guard_state_e;   //! drive guard FSM states
    (* fsm_safe_state = "reset_state" *)
    guard_state_e guard_state = GUARD_RESET;      //! drive guard current state
    guard_state_e guard_next_state;               //! drive guard next state (combinational)
    logic        guard_in_reset;                  //! drive guard is in GUARD_RESET (clears the activity detection)
    logic        first_window;                    //! ignore the window that was already running when LISTEN began
    logic        driving_reg = 1'b0;              //! output register for driving (powers up off)
    logic        role_conflict_reg = 1'b0;        //! output register for role_conflict (powers up 0)
    logic [7:0]  pin_output_enable_reg = 8'h00;   //! output register for pin_output_enable (powers up off: never drive before the first clock)

    // ---------------- Reset synchroniser ----------------
    snn_reset_synchroniser u_user_reset_synchroniser (   //! rst into user_clk
        .i_clk(i_user_clk), .i_rst_in(i_rst), .o_rst_out(user_rst)
    );

    // ---------------- Assigns ----------------
    assign guard_in_reset = (guard_state == GUARD_RESET);
    assign role_change = (i_role != active_role);
    assign tx_row      = {i_phy_tx_data, forwarded_clk};
    assign rx_row      = active_role ? i_pin_in[3:0] : i_pin_in[7:4];

    // ---------------- Forwarded clock ----------------
`ifdef SYNTHESIS
    ODDRE1 u_forwarded_clock_oddr (.C(i_user_clk), .D1(1'b0), .D2(1'b1), .SR(1'b0), .Q(forwarded_clk));
`else
    assign forwarded_clk = ~i_user_clk;
`endif

    // ---------------- Received clock ----------------
`ifdef SYNTHESIS
    BUFGMUX_CTRL u_rx_clock_mux (.I0(i_pin_in[4]), .I1(i_pin_in[0]), .S(active_role), .O(o_phy_rx_clk));
`else
    assign o_phy_rx_clk = rx_row[0];
`endif

    // ---------------- FSM: drive guard ----------------
    //! Next-state logic: reset has priority, then the transitions (decided at window ends); a role change restarts
    always_comb begin : guard_next_state_logic
        guard_next_state = guard_state;
        if (user_rst) guard_next_state = GUARD_RESET;
        else begin
            case (guard_state)
                GUARD_RESET:    guard_next_state = GUARD_LISTEN;
                GUARD_LISTEN:   if (window_end_pulse && !first_window) begin
                                    if (drive_row_active)                     guard_next_state = GUARD_CONFLICT;
                                    else if (!active_role || listen_row_active) guard_next_state = GUARD_DRIVE;
                                end
                GUARD_CONFLICT: if (window_end_pulse && !drive_row_active)    guard_next_state = GUARD_LISTEN;
                GUARD_DRIVE:    ;
                default:        guard_next_state = GUARD_RESET;              // self-healing
            endcase
            if (role_change && guard_next_state != GUARD_RESET) guard_next_state = GUARD_LISTEN;
        end
    end

    //! State register
    always_ff @(posedge i_user_clk) begin : guard_state_register
        guard_state <= guard_next_state;
    end

    // ---------------- State outputs: role ----------------
    //! Active role follows the role input one cycle later (the difference restarts the guard)
    always_ff @(posedge i_user_clk) begin : active_role_register
        active_role <= i_role;
    end

    //! First window flag: set in GUARD_RESET or on a role change, cleared at the next window end
    always_ff @(posedge i_user_clk) begin : first_window_register
        if (guard_in_reset || role_change) first_window <= 1'b1;
        else if (window_end_pulse)   first_window <= 1'b0;
    end

    // ---------------- State outputs: activity detection ----------------
    //! Synchronises d0 of both rows into user_clk and keeps the previous samples
    always_ff @(posedge i_user_clk) begin : activity_samplers
        drive_row_sample_sync      <= {drive_row_sample_sync[0],  active_role ? i_pin_in[5] : i_pin_in[1]};
        listen_row_sample_sync     <= {listen_row_sample_sync[0], active_role ? i_pin_in[1] : i_pin_in[5]};
        drive_row_sample_previous  <= drive_row_sample_sync[1];
        listen_row_sample_previous <= listen_row_sample_sync[1];
    end

    //! Counts d0 toggles of both rows per window and decides "active" at each window end; cleared in GUARD_RESET
    always_ff @(posedge i_user_clk) begin : activity_window
        window_end_pulse <= 1'b0;
        if (guard_in_reset) begin
            window_count            <= '0;
            drive_row_toggle_count  <= '0;
            listen_row_toggle_count <= '0;
            drive_row_active        <= 1'b0;
            listen_row_active       <= 1'b0;
        end else if (window_count >= 16'(ACTIVITY_WINDOW_CYCLES - 1)) begin
            drive_row_active        <= (drive_row_toggle_count  >= 16'(ACTIVITY_MIN_TOGGLES));
            listen_row_active       <= (listen_row_toggle_count >= 16'(ACTIVITY_MIN_TOGGLES));
            window_end_pulse        <= 1'b1;
            window_count            <= '0;
            drive_row_toggle_count  <= '0;
            listen_row_toggle_count <= '0;
        end else begin
            window_count <= window_count + 1'b1;
            if (drive_row_sample_sync[1]  != drive_row_sample_previous)  drive_row_toggle_count  <= drive_row_toggle_count  + 1'b1;
            if (listen_row_sample_sync[1] != listen_row_sample_previous) listen_row_toggle_count <= listen_row_toggle_count + 1'b1;
        end
    end

    // ---------------- Outputs ----------------
    //! Status and pad output enables, registered from the next state (same timing as the state register;
    //! GUARD_RESET decodes to all off, so they power up and reset to 0)
    always_ff @(posedge i_user_clk) begin : output_registers
        driving_reg           <= (guard_next_state == GUARD_DRIVE);
        role_conflict_reg     <= (guard_next_state == GUARD_CONFLICT);
        pin_output_enable_reg <= (guard_next_state != GUARD_DRIVE) ? 8'h00 :
                                 i_role                              ? 8'hF0 : 8'h0F;
    end

    // ---------------- Final assigns ----------------
    assign o_driving           = driving_reg;
    assign o_role_conflict     = role_conflict_reg;
    assign o_pin_output_enable = pin_output_enable_reg;
    // Combinational on purpose: the drive row carries the forwarded clock and
    // the PHY's serializer flip-flops straight to the pads (no extra delay).
    assign o_pin_out           = active_role ? {tx_row, 4'b0000} : {4'b0000, tx_row};
    assign o_phy_rx_data       = rx_row[3:1];
endmodule
