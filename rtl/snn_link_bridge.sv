`timescale 1ns/1ps
//! snn_link_bridge - AXI-Stream <-> link PHY <-> AXI-Stream bridge.
//!
//! One instance per physical link. It connects the system clock domain to
//! any PHY with the Aurora 64B/66B framing user interface: the Xilinx Aurora
//! IP or the Pmod PHY (snn_pmod_link_phy).
//!
//!   sys_clk                                      user_clk
//!   s_axis -> [TX dual-clock FIFO, packet mode] -> TX FSM (credit gate, credit insert) -> phy_tx
//!   m_axis <- [RX dual-clock FIFO]              <- RX FSM (credit strip, terminator)    <- phy_rx
//!
//! Why not wire AXI-Stream straight into the PHY:
//!  1. Clock-domain crossing.
//!  2. The PHY's RX has no tready. Credit-based flow control: a sender never
//!     transmits more beats than the receiver's RX FIFO can hold. Credits are
//!     in-band 1-beat PKT_CREDIT frames, so any framed PHY works. Each side
//!     advertises its own buffer at link-up.
//!  3. Link loss: a frame cut short is closed with a terminator
//!     (m_axis_tuser=1, tlast=1); the rest of a half-sent TX frame is flushed;
//!     frames not yet started wait for the link.
//!  4. Error marking end to end: a frame whose last beat has tuser=1 is sent
//!     with tkeep = ERROR_TKEEP on that beat and re-marked tuser=1 by the far
//!     bridge, so an aborted frame stays aborted across every hop.
//!     (Check in PG074 that ERROR_TKEEP is a legal last-beat tkeep for your PHY.)
//!
//! Resets are fully synchronous. rst is a reset level from any clock domain
//! (hold it >= 3 cycles of the slower clock); an snn_reset_synchroniser brings
//! it into sys_clk (sys_rst) and user_clk (user_rst). Every FSM below sits in
//! its RESET state while its domain's reset is high (the reset input forces
//! RESET from every state), and the registers each FSM owns are cleared while
//! it is in RESET.
//!
//! FSMs, every illegal encoding returns to the RESET state:
//!   TX (user_clk):
//!        TX_RESET -> TX_LINK_DOWN -> TX_IDLE -> TX_SEND_CREDIT (credit beat stalled) -> TX_IDLE
//!                                            -> TX_SEND_FRAME (frame in flight)       -> TX_IDLE
//!        link loss in TX_SEND_FRAME -> TX_FLUSH_FRAME (discard rest of frame) -> TX_LINK_DOWN
//!   RX (user_clk):
//!        RX_RESET -> RX_IDLE (expect header) -> RX_IN_FRAME -> RX_IDLE
//!        link loss / watchdog in RX_IN_FRAME -> RX_WRITE_TERMINATOR -> RX_IDLE
//!   USER (user_clk): USER_RESET -> USER_RUN. Owns credit tracking, the TX
//!        frame length and the event toggles (kept apart from TX/RX so that an
//!        illegal-state recovery of TX or RX does not wipe credits or counters).
//!   SYS (sys_clk):   SYS_RESET -> SYS_RUN. Owns the sys_clk synchronisers,
//!        the link reset request and the event counters.
//!
//! Watchdogs (WATCHDOG_CYCLES user_clk cycles, 0 = off):
//!   TX: data or a credit waiting but nothing accepted (credits lost, PHY
//!   stuck). RX: stuck mid-frame with the link up. Either one requests a
//!   link reset (sys_link_reset_request, held LINK_RESET_HOLD_CYCLES sys_clk
//!   cycles; wire it to the PHY's reset). Re-initialising the link rebuilds
//!   credits from scratch on both sides, which heals a lost-credit deadlock.
//!   Set WATCHDOG_CYCLES above the longest legal backpressure stall.
//!
//! User contract (s_axis): 64-bit beats, beat 0 of each frame is a snn_hdr_t
//! whose ptype is not PKT_CREDIT; frames <= MAX_FRAME_BEATS beats.
//! Parameter rules: 2**RX_FIFO_ADDR_WIDTH - CREDIT_THRESHOLD >= MAX_FRAME_BEATS,
//! 2**TX_FIFO_ADDR_WIDTH >= MAX_FRAME_BEATS.
module snn_link_bridge import snn_pkg::*; #(
    parameter int         TX_FIFO_ADDR_WIDTH     = 9,        //! log2 of the TX FIFO depth (beats)
    parameter int         RX_FIFO_ADDR_WIDTH     = 9,        //! log2 of the RX FIFO depth (beats); <= 15
    parameter int         MAX_FRAME_BEATS        = 64,       //! longest legal frame (beats); TX needs this many credits to start a frame
    parameter int         CREDIT_THRESHOLD       = 32,       //! advertise credits once this many RX slots are free and unadvertised
    parameter int         WATCHDOG_CYCLES        = 1 << 20,  //! user_clk cycles without progress before a link reset (0 = off)
    parameter int         LINK_RESET_HOLD_CYCLES = 256,      //! sys_clk cycles sys_link_reset_request is held high
    parameter logic [7:0] ERROR_TKEEP            = 8'hF0     //! tkeep sent on the last beat of an aborted frame
)(
    // ---------------- I/O ----------------
    input  logic        i_rst,                     //! reset level for both domains, any clock domain, active high

    // system side (sys_clk)
    input  logic        i_sys_clk,                 //! system clock
    input  logic [63:0] i_s_axis_tdata,            //! frames to send: beat data
    input  logic        i_s_axis_tlast,            //! frames to send: last beat of the frame
    input  logic        i_s_axis_tuser,            //! frames to send: 1 on the last beat = frame aborted
    input  logic        i_s_axis_tvalid,           //! frames to send: beat valid
    output logic        o_s_axis_tready,           //! frames to send: TX FIFO has space
    output logic [63:0] o_m_axis_tdata,            //! received frames: beat data
    output logic        o_m_axis_tlast,            //! received frames: last beat of the frame
    output logic        o_m_axis_tuser,            //! received frames: 1 on the last beat = frame aborted / truncated
    output logic        o_m_axis_tvalid,           //! received frames: beat valid
    input  logic        i_m_axis_tready,           //! received frames: consumer takes the beat
    output logic        o_sys_link_up,             //! PHY channel up, synchronised to sys_clk
    output logic        o_sys_link_reset_request,  //! to the PHY reset: held LINK_RESET_HOLD_CYCLES after a watchdog event
    output logic        o_sys_watchdog_pulse,      //! 1-cycle pulse per watchdog event
    output logic [15:0] o_sys_rx_truncated_count,  //! received frames closed with a terminator (saturating)
    output logic [15:0] o_sys_rx_overflow_count,   //! received beats dropped because the RX FIFO was full (saturating)
    output logic [15:0] o_sys_tx_flush_count,      //! TX frames cut short by link loss (saturating)
    output logic [15:0] o_sys_oversize_count,      //! TX frames longer than MAX_FRAME_BEATS (saturating)
    output logic [15:0] o_sys_watchdog_count,      //! watchdog events / link reset requests (saturating)

    // PHY framing user interface (user_clk)
    input  logic        i_user_clk,                //! PHY user clock
    input  logic        i_phy_channel_up,          //! PHY link is up
    output logic [63:0] o_phy_tx_tdata,            //! to the PHY: beat data
    output logic [7:0]  o_phy_tx_tkeep,            //! to the PHY: byte keep (ERROR_TKEEP on an aborted frame's last beat)
    output logic        o_phy_tx_tlast,            //! to the PHY: last beat of the frame
    output logic        o_phy_tx_tvalid,           //! to the PHY: beat valid
    input  logic        i_phy_tx_tready,           //! to the PHY: PHY takes the beat
    input  logic [63:0] i_phy_rx_tdata,            //! from the PHY: beat data
    input  logic [7:0]  i_phy_rx_tkeep,            //! from the PHY: byte keep (not 8'hFF on a last beat = aborted)
    input  logic        i_phy_rx_tlast,            //! from the PHY: last beat of the frame
    input  logic        i_phy_rx_tvalid            //! from the PHY: beat valid (no ready: must be taken)
);
    // ---------------- Signals ----------------
    localparam int RX_FIFO_DEPTH = 1 << RX_FIFO_ADDR_WIDTH;  //! RX FIFO depth (beats)

    // resets
    logic user_rst;                                //! rst synchronised into user_clk
    logic sys_rst;                                 //! rst synchronised into sys_clk

    // TX FIFO (sys_clk -> user_clk), word = {error, last, data}
    logic        tx_fifo_full;                     //! TX FIFO full (write side)
    logic        tx_fifo_read_valid;               //! TX FIFO head beat valid (a complete frame is available)
    logic        tx_fifo_read_ready;               //! pop the TX FIFO head beat
    logic [65:0] tx_fifo_read_data;                //! TX FIFO head word {error, last, data}
    logic        tx_fifo_last;                     //! TX FIFO head beat is a frame's last beat
    logic        tx_fifo_error;                    //! TX FIFO head beat is the last beat of an aborted frame

    // RX FIFO (user_clk -> sys_clk), word = {error, last, data}
    logic                        rx_fifo_full;          //! RX FIFO full (write side)
    logic [RX_FIFO_ADDR_WIDTH:0] rx_fifo_read_ptr;      //! RX FIFO read pointer, synchronised to user_clk
    logic [RX_FIFO_ADDR_WIDTH:0] rx_fifo_write_ptr;     //! RX FIFO write pointer (user_clk)
    logic                        rx_fifo_write_enable;  //! write rx_fifo_write_data this cycle
    logic [65:0]                 rx_fifo_write_data;    //! RX FIFO write word {error, last, data}
    logic [65:0]                 rx_fifo_read_data;     //! RX FIFO head word {error, last, data}

    // FSMs
    typedef enum logic [2:0] {TX_RESET, TX_LINK_DOWN, TX_IDLE, TX_SEND_CREDIT, TX_SEND_FRAME, TX_FLUSH_FRAME} tx_state_e;  //! TX FSM states (user_clk)
    typedef enum logic [2:0] {RX_RESET, RX_IDLE, RX_IN_FRAME, RX_WRITE_TERMINATOR} rx_state_e;  //! RX FSM states (user_clk); 3 bits so illegal encodings exist
    typedef enum logic {USER_RESET, USER_RUN} user_state_e;  //! user_clk datapath FSM states (credits, frame length, event toggles)
    typedef enum logic {SYS_RESET, SYS_RUN} sys_state_e;     //! sys_clk FSM states (synchronisers, link reset request, counters)
    (* fsm_safe_state = "reset_state" *)
    tx_state_e   tx_state = TX_RESET;              //! TX FSM current state
    tx_state_e   tx_next_state;                    //! TX FSM next state (combinational)
    (* fsm_safe_state = "reset_state" *)
    rx_state_e   rx_state = RX_RESET;              //! RX FSM current state
    rx_state_e   rx_next_state;                    //! RX FSM next state (combinational)
    (* fsm_safe_state = "reset_state" *)
    user_state_e user_state = USER_RESET;          //! user_clk datapath FSM current state
    user_state_e user_next_state;                  //! user_clk datapath FSM next state (combinational)
    (* fsm_safe_state = "reset_state" *)
    sys_state_e  sys_state = SYS_RESET;            //! sys_clk FSM current state
    sys_state_e  sys_next_state;                   //! sys_clk FSM next state (combinational)
    logic        user_in_reset;                    //! user_clk datapath FSM is in USER_RESET
    logic        sys_in_reset;                     //! sys_clk FSM is in SYS_RESET

    // credit tracking (user_clk)
    logic [16:0]                 tx_credits;            //! beats the far RX FIFO can still take
    logic [15:0]                 tx_beat_count;         //! beats of the current TX frame sent so far
    logic [RX_FIFO_ADDR_WIDTH:0] rx_advertised_ptr;     //! RX FIFO position up to which credits have been advertised
    logic                        credit_pending;        //! a credit beat is waiting to be sent
    logic [15:0]                 credit_amount;         //! credits carried by the pending credit beat
    logic [RX_FIFO_ADDR_WIDTH:0] rx_advertise_limit;    //! highest RX position that may be advertised (one slot kept for a terminator)
    logic [RX_FIFO_ADDR_WIDTH:0] rx_unadvertised_raw;   //! rx_advertise_limit - rx_advertised_ptr (may wrap)
    logic [RX_FIFO_ADDR_WIDTH:0] rx_unadvertised;       //! free RX slots not yet advertised (0 if the raw value wrapped)

    // TX beat selection (user_clk)
    logic tx_select_credit;                        //! the PHY TX beat is the credit beat
    logic tx_present_data;                         //! the PHY TX beat is the TX FIFO head beat
    logic tx_present_valid;                        //! a beat is presented to the PHY (before channel_up gating)
    logic phy_tx_handshake;                        //! the PHY takes a beat this cycle
    logic credit_beat_sent;                        //! the credit beat is taken this cycle
    logic data_beat_sent;                          //! a TX FIFO beat is taken this cycle

    // RX beat classification (user_clk)
    snn_hdr_t rx_header;                           //! phy_rx_tdata viewed as a header
    logic     rx_credit_beat;                      //! the received beat is a credit beat (consumed here)
    logic     rx_data_beat;                        //! the received beat goes into the RX FIFO
    logic     rx_error_beat;                       //! the received beat is the last beat of an aborted frame

    // watchdogs (user_clk)
    logic tx_watchdog_arm;                         //! TX waits on the PHY / the far side for credits
    logic rx_watchdog_arm;                         //! RX is mid-frame with the link up
    logic tx_watchdog_expired;                     //! TX watchdog expiry pulse
    logic rx_watchdog_expired;                     //! RX watchdog expiry pulse

    // event toggles (user_clk -> sys_clk)
    logic rx_truncated_toggle;                     //! toggles per received frame closed with a terminator
    logic rx_overflow_toggle;                      //! toggles per received beat dropped on a full RX FIFO
    logic tx_flush_toggle;                         //! toggles per TX frame cut short by link loss
    logic oversize_toggle;                         //! toggles per oversize TX frame
    logic watchdog_toggle;                         //! toggles per watchdog expiry

    // status and counters (sys_clk)
    (* ASYNC_REG = "TRUE" *)
    logic [1:0]  link_up_sync;                     //! phy_channel_up synchroniser into sys_clk
    logic [2:0]  rx_truncated_sync;                //! rx_truncated_toggle synchroniser + edge detect
    logic [2:0]  rx_overflow_sync;                 //! rx_overflow_toggle synchroniser + edge detect
    logic [2:0]  tx_flush_sync;                    //! tx_flush_toggle synchroniser + edge detect
    logic [2:0]  oversize_sync;                    //! oversize_toggle synchroniser + edge detect
    logic [2:0]  watchdog_sync;                    //! watchdog_toggle synchroniser + edge detect
    logic        sys_watchdog_event;               //! a watchdog event arrived in sys_clk this cycle
    logic [15:0] link_reset_hold_count;            //! sys_clk cycles left to hold the link reset request
    logic        sys_link_reset_request_reg;       //! output register for sys_link_reset_request
    logic        sys_watchdog_pulse_reg;           //! output register for sys_watchdog_pulse
    logic [15:0] sys_rx_truncated_count_reg;       //! output register for sys_rx_truncated_count
    logic [15:0] sys_rx_overflow_count_reg;        //! output register for sys_rx_overflow_count
    logic [15:0] sys_tx_flush_count_reg;           //! output register for sys_tx_flush_count
    logic [15:0] sys_oversize_count_reg;           //! output register for sys_oversize_count
    logic [15:0] sys_watchdog_count_reg;           //! output register for sys_watchdog_count

    // synthesis translate_off
    initial begin
        assert (RX_FIFO_DEPTH - CREDIT_THRESHOLD >= MAX_FRAME_BEATS)
            else $error("%m: 2**RX_FIFO_ADDR_WIDTH - CREDIT_THRESHOLD must be >= MAX_FRAME_BEATS");
        assert ((1 << TX_FIFO_ADDR_WIDTH) >= MAX_FRAME_BEATS)
            else $error("%m: 2**TX_FIFO_ADDR_WIDTH must be >= MAX_FRAME_BEATS");
        assert (RX_FIFO_ADDR_WIDTH <= 15) else $error("%m: credit field is 16 bits, RX_FIFO_ADDR_WIDTH <= 15");
    end
    // synthesis translate_on

    // ---------------- Reset synchronisers ----------------
    snn_reset_synchroniser u_user_reset_synchroniser (  //! rst into user_clk
        .i_clk(i_user_clk), .i_rst_in(i_rst), .o_rst_out(user_rst)
    );
    snn_reset_synchroniser u_sys_reset_synchroniser (   //! rst into sys_clk
        .i_clk(i_sys_clk),  .i_rst_in(i_rst), .o_rst_out(sys_rst)
    );

    // ---------------- Assigns ----------------
    assign user_in_reset = (user_state == USER_RESET);
    assign sys_in_reset  = (sys_state  == SYS_RESET);

    assign tx_fifo_last  = tx_fifo_read_data[64];
    assign tx_fifo_error = tx_fifo_read_data[65];

    // Free RX space not yet advertised; one slot held back for a terminator.
    assign rx_advertise_limit  = rx_fifo_read_ptr + (RX_FIFO_ADDR_WIDTH+1)'(RX_FIFO_DEPTH - 1);   // wraps on purpose
    assign rx_unadvertised_raw = rx_advertise_limit - rx_advertised_ptr;
    assign rx_unadvertised     = (rx_unadvertised_raw <= (RX_FIFO_ADDR_WIDTH+1)'(RX_FIFO_DEPTH - 1)) ? rx_unadvertised_raw : '0;

    //! TX beat selection from the TX state: a frame starts only with
    //! MAX_FRAME_BEATS credits in hand and continues while any credit is left
    always_comb begin : tx_beat_select
        tx_select_credit = 1'b0;
        tx_present_data  = 1'b0;
        case (tx_state)
            TX_IDLE: begin
                tx_select_credit = credit_pending;
                tx_present_data  = !credit_pending && tx_fifo_read_valid && (tx_credits >= $bits(tx_credits)'(MAX_FRAME_BEATS));
            end
            TX_SEND_CREDIT: tx_select_credit = 1'b1;
            TX_SEND_FRAME:  tx_present_data  = tx_fifo_read_valid && (tx_credits != '0);
            default: ;
        endcase
    end
    assign tx_present_valid   = tx_select_credit | tx_present_data;
    assign phy_tx_handshake   = o_phy_tx_tvalid & i_phy_tx_tready;
    assign credit_beat_sent   = phy_tx_handshake & tx_select_credit;
    assign data_beat_sent     = phy_tx_handshake & tx_present_data;
    assign tx_fifo_read_ready = data_beat_sent | ((tx_state == TX_FLUSH_FRAME) & tx_fifo_read_valid);

    // RX beat classification
    assign rx_header      = i_phy_rx_tdata;
    assign rx_credit_beat = i_phy_channel_up & i_phy_rx_tvalid & (rx_state == RX_IDLE) & (rx_header.ptype == PKT_CREDIT);
    assign rx_data_beat   = i_phy_channel_up & i_phy_rx_tvalid & ~rx_credit_beat &
                            (rx_state != RX_WRITE_TERMINATOR) & (rx_state != RX_RESET);
    assign rx_error_beat  = i_phy_rx_tlast & (i_phy_rx_tkeep != 8'hFF);

    //! RX FIFO write: a terminator in RX_WRITE_TERMINATOR, else the received data beat
    always_comb begin : rx_fifo_write_select
        if (rx_state == RX_WRITE_TERMINATOR) begin
            rx_fifo_write_enable = ~rx_fifo_full;
            rx_fifo_write_data   = {1'b1, 1'b1, 64'd0};
        end else begin
            rx_fifo_write_enable = rx_data_beat & ~rx_fifo_full;
            rx_fifo_write_data   = {rx_error_beat, i_phy_rx_tlast, i_phy_rx_tdata};
        end
    end

    assign tx_watchdog_arm = i_phy_channel_up && ((tx_state == TX_IDLE && (tx_fifo_read_valid || credit_pending)) ||
                                                tx_state == TX_SEND_CREDIT || tx_state == TX_SEND_FRAME);
    assign rx_watchdog_arm = i_phy_channel_up && rx_state == RX_IN_FRAME;

    assign sys_watchdog_event = watchdog_sync[2] ^ watchdog_sync[1];

    // ---------------- FIFOs ----------------
    snn_dual_clock_fifo #(
        .DATA_WIDTH(66), .ADDR_WIDTH(TX_FIFO_ADDR_WIDTH), .PACKET_MODE(1'b1), .LAST_FLAG_BIT(64)
    ) u_tx_fifo (
        .i_rst(i_rst),
        .i_write_clk(i_sys_clk), .i_write_enable(i_s_axis_tvalid),
        .i_write_data({i_s_axis_tuser & i_s_axis_tlast, i_s_axis_tlast, i_s_axis_tdata}),
        .o_write_full(tx_fifo_full), .o_write_side_read_ptr(), .o_write_side_write_ptr(),
        .i_read_clk(i_user_clk), .o_read_valid(tx_fifo_read_valid), .o_read_data(tx_fifo_read_data),
        .i_read_ready(tx_fifo_read_ready));

    snn_dual_clock_fifo #(
        .DATA_WIDTH(66), .ADDR_WIDTH(RX_FIFO_ADDR_WIDTH), .PACKET_MODE(1'b0)
    ) u_rx_fifo (
        .i_rst(i_rst),
        .i_write_clk(i_user_clk), .i_write_enable(rx_fifo_write_enable), .i_write_data(rx_fifo_write_data),
        .o_write_full(rx_fifo_full), .o_write_side_read_ptr(rx_fifo_read_ptr), .o_write_side_write_ptr(rx_fifo_write_ptr),
        .i_read_clk(i_sys_clk), .o_read_valid(o_m_axis_tvalid), .o_read_data(rx_fifo_read_data),
        .i_read_ready(i_m_axis_tready));

    // ---------------- Watchdogs ----------------
    snn_progress_watchdog #(.COUNT_WIDTH(32)) u_tx_watchdog (
        .i_clk(i_user_clk), .i_rst(user_rst), .i_limit_cycles(32'(WATCHDOG_CYCLES)),
        .i_arm(tx_watchdog_arm), .i_progress(phy_tx_handshake), .o_expired_pulse(tx_watchdog_expired));

    snn_progress_watchdog #(.COUNT_WIDTH(32)) u_rx_watchdog (
        .i_clk(i_user_clk), .i_rst(user_rst), .i_limit_cycles(32'(WATCHDOG_CYCLES)),
        .i_arm(rx_watchdog_arm), .i_progress(i_phy_rx_tvalid), .o_expired_pulse(rx_watchdog_expired));

    // ---------------- FSM: TX ----------------
    //! TX next-state logic: stay by default, then the transitions
    always_comb begin : tx_next_state_logic
        tx_next_state = tx_state;
        if (user_rst) tx_next_state = TX_RESET;
        else case (tx_state)
            TX_RESET:     tx_next_state = TX_LINK_DOWN;  // leave reset once user_rst is low
            TX_LINK_DOWN: if (i_phy_channel_up) tx_next_state = TX_IDLE;
            TX_IDLE: begin
                if (!i_phy_channel_up)                          tx_next_state = TX_LINK_DOWN;
                else if (tx_select_credit && !phy_tx_handshake) tx_next_state = TX_SEND_CREDIT;  // hold the credit beat
                else if (tx_present_data) begin
                    if (!phy_tx_handshake)  tx_next_state = TX_SEND_FRAME;                       // hold the first beat
                    else if (!tx_fifo_last) tx_next_state = TX_SEND_FRAME;
                end
            end
            TX_SEND_CREDIT: begin
                if (!i_phy_channel_up)       tx_next_state = TX_LINK_DOWN;
                else if (phy_tx_handshake) tx_next_state = TX_IDLE;
            end
            TX_SEND_FRAME: begin
                if (!i_phy_channel_up)                     tx_next_state = TX_FLUSH_FRAME;
                else if (data_beat_sent && tx_fifo_last) tx_next_state = TX_IDLE;
            end
            TX_FLUSH_FRAME: begin
                if (tx_fifo_read_valid && tx_fifo_last) begin
                    if (i_phy_channel_up) tx_next_state = TX_IDLE;
                    else                tx_next_state = TX_LINK_DOWN;
                end
            end
            default: tx_next_state = TX_RESET;  // self-healing: illegal encoding -> reset
        endcase
    end

    //! TX state register
    always_ff @(posedge i_user_clk) begin : tx_state_register
        tx_state <= tx_next_state;
    end

    // ---------------- FSM: RX ----------------
    //! RX next-state logic: stay by default, then the transitions
    always_comb begin : rx_next_state_logic
        rx_next_state = rx_state;
        if (user_rst) rx_next_state = RX_RESET;
        else case (rx_state)
            RX_RESET: rx_next_state = RX_IDLE;  // leave reset once user_rst is low
            RX_IDLE: if (rx_data_beat && !i_phy_rx_tlast) rx_next_state = RX_IN_FRAME;
            RX_IN_FRAME: begin
                if (!i_phy_channel_up || rx_watchdog_expired) rx_next_state = RX_WRITE_TERMINATOR;
                else if (rx_data_beat && i_phy_rx_tlast)     rx_next_state = RX_IDLE;
            end
            RX_WRITE_TERMINATOR: if (!rx_fifo_full) rx_next_state = RX_IDLE;
            default: rx_next_state = RX_RESET;  // self-healing: illegal encoding -> reset
        endcase
    end

    //! RX state register
    always_ff @(posedge i_user_clk) begin : rx_state_register
        rx_state <= rx_next_state;
    end

    // ---------------- FSM: user_clk datapath ----------------
    //! user_clk datapath next-state logic: reset has priority, then RESET -> RUN
    always_comb begin : user_next_state_logic
        user_next_state = user_state;
        if (user_rst) user_next_state = USER_RESET;
        else case (user_state)
            USER_RESET: user_next_state = USER_RUN;    // leave reset once user_rst is low
            USER_RUN:   user_next_state = USER_RUN;
            default:    user_next_state = USER_RESET;  // self-healing: illegal encoding -> reset
        endcase
    end

    //! user_clk datapath state register
    always_ff @(posedge i_user_clk) begin : user_state_register
        user_state <= user_next_state;
    end

    // ---------------- FSM: sys_clk ----------------
    //! sys_clk next-state logic: reset has priority, then RESET -> RUN
    always_comb begin : sys_next_state_logic
        sys_next_state = sys_state;
        if (sys_rst) sys_next_state = SYS_RESET;
        else case (sys_state)
            SYS_RESET: sys_next_state = SYS_RUN;    // leave reset once sys_rst is low
            SYS_RUN:   sys_next_state = SYS_RUN;
            default:   sys_next_state = SYS_RESET;  // self-healing: illegal encoding -> reset
        endcase
    end

    //! sys_clk state register
    always_ff @(posedge i_sys_clk) begin : sys_state_register
        sys_state <= sys_next_state;
    end

    // ---------------- State outputs: credit tracking ----------------
    //! TX credits (spent per data beat, added per received credit beat) and
    //! RX credit advertising; cleared in USER_RESET, restarts while the link is down
    always_ff @(posedge i_user_clk) begin : credit_tracking
        if (user_in_reset) begin
            tx_credits        <= '0;
            credit_pending    <= 1'b0;
            credit_amount     <= '0;
            rx_advertised_ptr <= '0;
        end else if (!i_phy_channel_up) begin
            tx_credits        <= '0;
            credit_pending    <= 1'b0;
            rx_advertised_ptr <= rx_fifo_write_ptr;  // far side owns nothing after re-init
        end else begin
            tx_credits <= tx_credits
                        - (data_beat_sent ? 17'd1 : 17'd0)
                        + (rx_credit_beat ? {1'b0, rx_header.arg[15:0]} : 17'd0);
            if (credit_beat_sent) begin
                credit_pending <= 1'b0;
            end else if (!credit_pending &&
                         (rx_unadvertised >= $bits(rx_unadvertised)'(CREDIT_THRESHOLD) ||
                          (rx_unadvertised != '0 && tx_state == TX_IDLE && !tx_fifo_read_valid))) begin
                credit_pending    <= 1'b1;
                credit_amount     <= 16'(rx_unadvertised);
                rx_advertised_ptr <= rx_advertised_ptr + rx_unadvertised;
            end
        end
    end

    // ---------------- State outputs: TX frame length ----------------
    //! Beats of the current TX frame; flags frames longer than MAX_FRAME_BEATS; cleared in USER_RESET
    always_ff @(posedge i_user_clk) begin : tx_frame_length
        if (user_in_reset) begin
            tx_beat_count   <= '0;
            oversize_toggle <= 1'b0;
        end else begin
            if (data_beat_sent) begin
                tx_beat_count <= tx_fifo_last ? 16'd0 : tx_beat_count + 16'd1;
                if (tx_beat_count == 16'(MAX_FRAME_BEATS)) oversize_toggle <= ~oversize_toggle;
            end
            if (tx_state == TX_FLUSH_FRAME && tx_next_state != TX_FLUSH_FRAME) tx_beat_count <= '0;
        end
    end

    // ---------------- State outputs: error events ----------------
    //! Event toggles for the sys_clk counters: TX flush, RX truncation,
    //! RX overflow, watchdog expiry; cleared in USER_RESET
    always_ff @(posedge i_user_clk) begin : error_events
        if (user_in_reset) begin
            tx_flush_toggle     <= 1'b0;
            rx_truncated_toggle <= 1'b0;
            rx_overflow_toggle  <= 1'b0;
            watchdog_toggle     <= 1'b0;
        end else begin
            if (tx_state == TX_SEND_FRAME && tx_next_state == TX_FLUSH_FRAME)
                tx_flush_toggle <= ~tx_flush_toggle;
            if (rx_state == RX_WRITE_TERMINATOR && rx_next_state == RX_IDLE)
                rx_truncated_toggle <= ~rx_truncated_toggle;
            if (rx_data_beat && rx_fifo_full && rx_next_state != RX_WRITE_TERMINATOR)
                rx_overflow_toggle <= ~rx_overflow_toggle;
            if (tx_watchdog_expired || rx_watchdog_expired)
                watchdog_toggle <= ~watchdog_toggle;
        end
    end

    // ---------------- State outputs: sys_clk event synchronisers ----------------
    //! Brings the link state and the event toggles into sys_clk; cleared in SYS_RESET
    always_ff @(posedge i_sys_clk) begin : event_synchronisers
        if (sys_in_reset) begin
            link_up_sync      <= '0;
            rx_truncated_sync <= '0;
            rx_overflow_sync  <= '0;
            tx_flush_sync     <= '0;
            oversize_sync     <= '0;
            watchdog_sync     <= '0;
        end else begin
            link_up_sync      <= {link_up_sync[0], i_phy_channel_up};
            rx_truncated_sync <= {rx_truncated_sync[1:0], rx_truncated_toggle};
            rx_overflow_sync  <= {rx_overflow_sync[1:0],  rx_overflow_toggle};
            tx_flush_sync     <= {tx_flush_sync[1:0],     tx_flush_toggle};
            oversize_sync     <= {oversize_sync[1:0],     oversize_toggle};
            watchdog_sync     <= {watchdog_sync[1:0],     watchdog_toggle};
        end
    end

    // ---------------- State outputs: link reset request ----------------
    //! Counts down the link reset hold time after a watchdog event; cleared in SYS_RESET
    always_ff @(posedge i_sys_clk) begin : link_reset_hold
        if (sys_in_reset)                    link_reset_hold_count <= '0;
        else if (sys_watchdog_event)         link_reset_hold_count <= 16'(LINK_RESET_HOLD_CYCLES);
        else if (link_reset_hold_count != 0) link_reset_hold_count <= link_reset_hold_count - 1'b1;
    end

    // ---------------- Outputs ----------------
    //! Output registers: link reset request, watchdog pulse, saturating event counters; cleared in SYS_RESET
    always_ff @(posedge i_sys_clk) begin : output_registers
        if (sys_in_reset) begin
            sys_link_reset_request_reg <= 1'b0;
            sys_watchdog_pulse_reg     <= 1'b0;
            sys_rx_truncated_count_reg <= '0;
            sys_rx_overflow_count_reg  <= '0;
            sys_tx_flush_count_reg     <= '0;
            sys_oversize_count_reg     <= '0;
            sys_watchdog_count_reg     <= '0;
        end else begin
            // high exactly while link_reset_hold_count != 0 (same cycle as the counter)
            if (sys_watchdog_event)              sys_link_reset_request_reg <= (16'(LINK_RESET_HOLD_CYCLES) != 0);
            else if (link_reset_hold_count <= 1) sys_link_reset_request_reg <= 1'b0;
            sys_watchdog_pulse_reg <= sys_watchdog_event;
            if ((rx_truncated_sync[2] ^ rx_truncated_sync[1]) && ~&sys_rx_truncated_count_reg)
                sys_rx_truncated_count_reg <= sys_rx_truncated_count_reg + 1'b1;
            if ((rx_overflow_sync[2] ^ rx_overflow_sync[1]) && ~&sys_rx_overflow_count_reg)
                sys_rx_overflow_count_reg <= sys_rx_overflow_count_reg + 1'b1;
            if ((tx_flush_sync[2] ^ tx_flush_sync[1]) && ~&sys_tx_flush_count_reg)
                sys_tx_flush_count_reg <= sys_tx_flush_count_reg + 1'b1;
            if ((oversize_sync[2] ^ oversize_sync[1]) && ~&sys_oversize_count_reg)
                sys_oversize_count_reg <= sys_oversize_count_reg + 1'b1;
            if (sys_watchdog_event && ~&sys_watchdog_count_reg)
                sys_watchdog_count_reg <= sys_watchdog_count_reg + 1'b1;
        end
    end

    // ---------------- Final assigns ----------------
    assign o_sys_link_up            = link_up_sync[1];
    assign o_sys_link_reset_request = sys_link_reset_request_reg;
    assign o_sys_watchdog_pulse     = sys_watchdog_pulse_reg;
    assign o_sys_rx_truncated_count = sys_rx_truncated_count_reg;
    assign o_sys_rx_overflow_count  = sys_rx_overflow_count_reg;
    assign o_sys_tx_flush_count     = sys_tx_flush_count_reg;
    assign o_sys_oversize_count     = sys_oversize_count_reg;
    assign o_sys_watchdog_count     = sys_watchdog_count_reg;

    // Combinational by protocol: s_axis_tready follows the TX FIFO's full flag
    // (a flip-flop) in the same cycle.
    assign o_s_axis_tready = ~tx_fifo_full;

    // m_axis comes straight from the RX FIFO's registered output word.
    assign o_m_axis_tdata = rx_fifo_read_data[63:0];
    assign o_m_axis_tlast = rx_fifo_read_data[64];
    assign o_m_axis_tuser = rx_fifo_read_data[65];

    // Combinational by protocol: the PHY TX beat is the TX FIFO's registered
    // head word or the credit beat, selected by the TX state; tvalid must drop
    // in the same cycle the channel goes down, and a registered copy would
    // need a skid buffer and cost line rate.
    assign o_phy_tx_tvalid = i_phy_channel_up & tx_present_valid;
    assign o_phy_tx_tdata  = tx_select_credit ? mk_hdr(PKT_CREDIT, 8'h00, 8'h00, 8'h00, {16'h0, credit_amount})
                                            : tx_fifo_read_data[63:0];
    assign o_phy_tx_tlast  = tx_select_credit | tx_fifo_last;
    assign o_phy_tx_tkeep  = (!tx_select_credit && tx_fifo_last && tx_fifo_error) ? ERROR_TKEEP : 8'hFF;
endmodule
