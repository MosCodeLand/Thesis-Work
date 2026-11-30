// ---------------------------------------------------------------------------
// snn_pmod_link_phy - "Aurora over Pmod": a 64B/66B link PHY for plain I/O pins
// ---------------------------------------------------------------------------
//! "Aurora over Pmod": a 64B/66B link PHY on plain I/O pins.
//!
//! For boards whose FPGA has no transceivers (AUP-ZU3 / XCZU3EG). The user
//! side is the same Aurora 64B/66B framing interface the Aurora IP presents
//! (tdata/tkeep/tlast/tvalid/tready on TX, no tready on RX, channel_up), so
//! snn_link_bridge and everything above it are unchanged. Boards with
//! transceivers keep the real Aurora IP.
//!
//! **Pins** per direction: DATA_LANES data wires + 1 forwarded clock. With an
//! 8-pin Pmod: 3 data + clock each way. 66 % DATA_LANES must be 0, so one
//! 66-bit block takes CLOCKS_PER_BLOCK = 66/DATA_LANES clocks (22 for 3 lanes).
//! Data leaves on user_clk rising edges; the forwarded clock is ~user_clk, so
//! the receiver samples mid-bit (see snn_pmod_pin_interface).
//!
//! **Line format** (64B/66B, as Aurora): 2-bit sync header (01 data,
//! 10 control) + 64-bit payload, scrambled with the self-synchronous
//! x^58 + x^39 + 1 scrambler. Control blocks, payload[7:0] = block type:
//! - IDLE 0x1E between frames; payload[13:8] = the sender's link status,
//!   sent 3 times (used only if all three copies agree)
//! - FILL 0x2D inside a frame (gap); carries the link status like IDLE
//! - END  0x87 closes a frame; [15:8] tkeep of the last beat, [47:16] CRC-32
//!   over every beat's data and then the tkeep byte
//!
//! A frame is one DATA block per beat, then END. The receiver holds one beat
//! back so it can put tlast on it when END arrives. A CRC mismatch, a bad sync
//! header or an unexpected block inside a frame closes the frame with
//! tkeep = ABORT_TKEEP (the bridge's "aborted" marker), so a corrupted frame is
//! never delivered as good data. Frames already marked aborted by the sender
//! keep that marker.
//!
//! **Link bring-up** (link status field, both sides): 0 = not locked,
//! 1 = receiving locked blocks, 2 = up. A side goes UP when it is locked and
//! the peer reports >= 1, and raises channel_up only when the peer reports 2
//! and it has itself sent a block announcing 2 (up_status_sent). That ordering
//! guarantees the peer's decoder is running before the first data frame (the
//! bridge's first credit frame) arrives. Any fault (loss of lock, no blocks,
//! peer status 0, link_reset) sends the side through LINK_RETRAIN, during
//! which it reports 0, so the peer always drops too: both bridges see
//! channel_up fall and rebuild their credits.
//!
//! **Resets** are fully synchronous. rst (any clock domain) is brought into
//! user_clk by an snn_reset_synchroniser. The received clock domain
//! (pin_rx_clk) is reset by rx_domain_reset, a user_clk flip-flop that is high
//! in LINK_RESET and LINK_RETRAIN; it is brought into pin_rx_clk by a second
//! snn_reset_synchroniser (powers up in reset, so a received clock that starts
//! late still gets a reset on its first edges). A synchronous reset cannot
//! reach a domain whose clock is stopped, so the RX domain acknowledges it:
//! rx_reset_ack (the lock FSM is in LOCK_RESET, synchronised back to user_clk).
//! LINK_RETRAIN is left only once the acknowledge is seen, and rx_locked is
//! ignored while rx_domain_reset or the acknowledge is high. With no received
//! clock the side simply stays in LINK_RETRAIN (link down, reports 0, no
//! watchdog armed, no retrain counted) until the peer clock returns.
//!
//! **FSMs** (all self-healing: an illegal encoding returns to the RESET state):
//! - link    (user_clk): LINK_RESET (rst) -> LINK_RETRAIN (rx domain reset,
//!   held >= RESET_HOLD_CYCLES and until rx_reset_ack) -> LINK_WAIT_PEER ->
//!   LINK_UP; any fault -> LINK_RETRAIN
//! - TX      (user_clk): TX_RESET -> TX_IDLE -> TX_SEND_FRAME -> TX_SEND_END
//! - lock    (rx clock): LOCK_RESET (synchronised rx_domain_reset) ->
//!   LOCK_HUNT (slip one clock per bad header) ->
//!   LOCK_LOCKED (LOCK_BAD_HEADERS bad headers in LOCK_WINDOW_BLOCKS -> HUNT)
//! - decoder (user_clk): DECODE_RESET -> DECODE_IDLE -> DECODE_FRAME ->
//!   DECODE_IDLE / DECODE_DISCARD
//!
//! **Watchdogs**
//! - alive: no locked block for ALIVE_TIMEOUT_CYCLES (cable pulled, peer clock
//!   stopped) -> link down and retrain.
//! - training: locked but the handshake never completes (LINK_WAIT_PEER with
//!   lock, or LINK_UP without the peer reaching UP) for
//!   TRAINING_TIMEOUT_CYCLES -> retrain from LINK_RETRAIN (clears a false lock).
//!   An empty port (no cable, no blocks) is not a fault and raises nothing.
`timescale 1ns/1ps
module snn_pmod_link_phy #(
    parameter int         DATA_LANES              = 3,        //! data wires per direction (must divide 66)
    parameter logic [7:0] ABORT_TKEEP             = 8'hF0,    //! tkeep that marks a frame as aborted (bridge convention)
    parameter int         LOCK_GOOD_HEADERS       = 64,       //! consecutive good sync headers needed to lock (<= 256)
    parameter int         LOCK_WINDOW_BLOCKS      = 1024,     //! window, in blocks, for counting bad headers while locked (<= 2048)
    parameter int         LOCK_BAD_HEADERS        = 16,       //! bad headers within one window that drop the lock (<= 32)
    parameter int         RESET_HOLD_CYCLES       = 256,      //! user_clk cycles spent in LINK_RETRAIN (minimum)
    parameter int         ALIVE_TIMEOUT_CYCLES    = 1024,     //! user_clk cycles without a received block -> link down
    parameter int         TRAINING_TIMEOUT_CYCLES = 1 << 16   //! user_clk cycles of incomplete handshake -> retrain
)(
    // ---------------- I/O ----------------
    input  logic                  i_rst,                        //! reset level, any clock domain, active high
    input  logic                  i_user_clk,                   //! local link clock (also forwarded to the peer)
    input  logic                  i_link_reset,                 //! retrain request, level, any clock domain (bridge link reset)
    output logic                  o_channel_up,                 //! link up in both directions (Aurora channel_up)

    // Aurora 64B/66B framing user interface (user_clk)
    input  logic [63:0]           i_tx_tdata,                   //! TX beat data
    input  logic [7:0]            i_tx_tkeep,                   //! TX byte enables (sent with the last beat)
    input  logic                  i_tx_tlast,                   //! TX last beat of a frame
    input  logic                  i_tx_tvalid,                  //! TX beat valid
    output logic                  o_tx_tready,                  //! TX beat taken this cycle (combinational, see Final assigns)
    output logic [63:0]           o_rx_tdata,                   //! RX beat data
    output logic [7:0]            o_rx_tkeep,                   //! RX byte enables on the last beat (ABORT_TKEEP = aborted frame)
    output logic                  o_rx_tlast,                   //! RX last beat of a frame
    output logic                  o_rx_tvalid,                  //! RX beat valid (no backpressure, as Aurora)

    // pins
    output logic [DATA_LANES-1:0] o_pin_tx_data,                //! TX data wires (forward ~user_clk alongside)
    input  logic                  i_pin_rx_clk,                 //! clock forwarded by the peer
    input  logic [DATA_LANES-1:0] i_pin_rx_data,                //! RX data wires, sampled on pin_rx_clk

    // status (user_clk)
    output logic                  o_status_rx_locked,           //! receiver has block lock
    output logic [1:0]            o_status_peer_link,           //! peer's link status (0 not locked, 1 locked, 2 up)
    output logic [15:0]           o_crc_error_count,            //! frames closed as aborted because of a CRC mismatch (wraps)
    output logic [15:0]           o_block_error_count,          //! bad headers / unexpected blocks (wraps)
    output logic [15:0]           o_retrain_count,              //! link re-initialisations (wraps)
    output logic                  o_watchdog_expired_pulse      //! 1-cycle pulse per alive or training watchdog expiry
);
    // ---------------- Signals ----------------
    localparam int          CLOCKS_PER_BLOCK   = 66 / DATA_LANES;      //! user_clk cycles per 66-bit block
    localparam logic [1:0]  HEADER_DATA        = 2'b01;                //! sync header of a data block
    localparam logic [1:0]  HEADER_CONTROL     = 2'b10;                //! sync header of a control block
    localparam logic [7:0]  BLOCK_TYPE_IDLE    = 8'h1E;                //! control block: idle between frames
    localparam logic [7:0]  BLOCK_TYPE_FILL    = 8'h2D;                //! control block: gap inside a frame
    localparam logic [7:0]  BLOCK_TYPE_END     = 8'h87;                //! control block: end of frame (tkeep + CRC)
    localparam logic [31:0] CRC_INIT           = 32'hFFFF_FFFF;        //! CRC-32 start value
    localparam logic [57:0] TX_SCRAMBLER_SEED  = 58'h2AA_AAAA_AAAA_AAAA; //! TX scrambler state after reset
    localparam logic [1:0]  LINK_STATUS_DOWN   = 2'd0;                 //! link status field: not locked
    localparam logic [1:0]  LINK_STATUS_LOCKED = 2'd1;                 //! link status field: receiving locked blocks
    localparam logic [1:0]  LINK_STATUS_UP     = 2'd2;                 //! link status field: up
    localparam logic [1:0]  LINK_STATUS_ILLEGAL = 2'd3;                //! link status field: never sent, treated as down

    // synthesis translate_off
    initial assert (66 % DATA_LANES == 0) else $error("%m: DATA_LANES must divide 66 (1,2,3,6,11,...)");
    // synthesis translate_on

    //! CRC-32 (reflected, polynomial 0xEDB88320) of 64 bits, LSB first
    function automatic logic [31:0] crc32_update_64(input logic [31:0] crc, input logic [63:0] data);
        logic [31:0] result;
        result = crc;
        for (int i = 0; i < 64; i++) result = (result[0] ^ data[i]) ? ((result >> 1) ^ 32'hEDB8_8320) : (result >> 1);
        return result;
    endfunction

    //! Scrambles 64 bits; returns {new_scrambler_state[57:0], scrambled[63:0]}
    function automatic logic [121:0] scramble_64(input logic [57:0] state, input logic [63:0] data);
        logic [57:0] next_state;
        logic [63:0] scrambled;
        next_state = state;
        for (int i = 0; i < 64; i++) begin
            scrambled[i] = data[i] ^ next_state[38] ^ next_state[57];
            next_state   = {next_state[56:0], scrambled[i]};
        end
        return {next_state, scrambled};
    endfunction

    //! Descrambles 64 bits; returns {new_descrambler_state[57:0], descrambled[63:0]}
    function automatic logic [121:0] descramble_64(input logic [57:0] state, input logic [63:0] data);
        logic [57:0] next_state;
        logic [63:0] descrambled;
        next_state = state;
        for (int i = 0; i < 64; i++) begin
            descrambled[i] = data[i] ^ next_state[38] ^ next_state[57];
            next_state     = {next_state[56:0], data[i]};
        end
        return {next_state, descrambled};
    endfunction

    // user_clk reset and synchronisers
    logic        user_rst;                         //! rst synchronised into user_clk, active high
    logic [1:0]  link_reset_sync;                  //! link_reset synchroniser into user_clk (cleared in LINK_RESET: no X at start)
    logic        link_reset_request;               //! synchronised link_reset

    // link FSM
    typedef enum logic [2:0] {LINK_RESET, LINK_RETRAIN, LINK_WAIT_PEER, LINK_UP} link_state_e;   //! link FSM states
    (* fsm_safe_state = "reset_state" *)
    link_state_e link_state = LINK_RESET;          //! link FSM current state
    link_state_e link_next_state;                  //! link FSM next state (combinational)
    logic        link_in_reset;                    //! link FSM is in LINK_RESET (clears the link registers)
    logic        link_fault;                       //! a reason to leave LINK_WAIT_PEER / LINK_UP for LINK_RETRAIN
    logic        peer_status_valid;                //! peer reports locked or up (1 or 2)
    logic [15:0] reset_hold_count;                 //! cycles spent in LINK_RETRAIN (saturates)
    logic        rx_domain_reset = 1'b1;           //! reset level for the RX clock domain: high in LINK_RESET / LINK_RETRAIN (user_clk flip-flop)
    logic [1:0]  rx_reset_ack_sync;                //! rx_reset_ack_flag synchroniser into user_clk (cleared in LINK_RESET)
    logic        rx_reset_ack;                     //! the RX domain is in LOCK_RESET (synchronised into user_clk)
    logic        rx_locked;                        //! receiver lock, in user_clk (0 while rx_domain_reset or rx_reset_ack)
    logic        rx_alive;                         //! blocks are arriving (cleared by the alive watchdog)
    logic [1:0]  peer_link_status;                 //! peer's link status from its IDLE/FILL blocks (triple-checked)
    logic [1:0]  local_link_status;                //! our link status, sent in every IDLE/FILL block
    logic        up_status_sent;                   //! a block announcing status 2 (up) has gone out since LINK_UP
    logic        alive_watchdog_expired_pulse;     //! no block for ALIVE_TIMEOUT_CYCLES
    logic        training_watchdog_expired_pulse;  //! handshake incomplete for TRAINING_TIMEOUT_CYCLES
    logic        training_watchdog_arm;            //! locked but the handshake is not finished
    logic        channel_up_reg;                   //! output register for channel_up
    logic [15:0] retrain_count_reg;                //! output register for retrain_count

    // TX: block builder + serializer
    typedef enum logic [2:0] {TX_RESET, TX_IDLE, TX_SEND_FRAME, TX_SEND_END} tx_state_e;   //! TX FSM states
    (* fsm_safe_state = "reset_state" *)
    tx_state_e   tx_state = TX_RESET;              //! TX FSM current state
    tx_state_e   tx_next_state;                    //! TX FSM next state (combinational)
    logic        tx_in_reset;                      //! TX FSM is in TX_RESET (clears the serializer, scrambler and CRC)
    logic [6:0]  serializer_count;                 //! clock within the block being shifted out (0 .. CLOCKS_PER_BLOCK-1)
    logic        block_load;                       //! last clock of a block: load the next block this cycle
    logic        tx_sending;                       //! link up and channel up: frames may be sent
    logic        tx_beat_accepted;                 //! a user beat is taken into the next block
    logic [1:0]  tx_block_header;                  //! sync header of the next block
    logic [63:0] tx_block_payload;                 //! unscrambled payload of the next block
    logic [31:0] tx_end_crc;                       //! CRC sent in the END block: frame CRC continued over tx_last_tkeep
    logic [65:0] tx_shift_register;                //! block being shifted out, DATA_LANES bits per clock, LSB first
    logic [57:0] tx_scrambler_state;               //! TX scrambler state
    logic [31:0] tx_frame_crc;                     //! running CRC of the frame being sent
    logic [7:0]  tx_last_tkeep;                    //! tkeep of the frame's last beat, sent in END

    // RX: capture, block lock, descramble (forwarded clock domain)
    typedef enum logic [1:0] {LOCK_RESET, LOCK_HUNT, LOCK_LOCKED} lock_state_e;   //! lock FSM states
    (* fsm_safe_state = "reset_state" *)
    lock_state_e lock_state = LOCK_RESET;          //! lock FSM current state (pin_rx_clk)
    lock_state_e lock_next_state;                  //! lock FSM next state (combinational)
    logic        rx_rst;                           //! rx_domain_reset synchronised into pin_rx_clk, active high
    logic        rx_in_reset;                      //! lock FSM is in LOCK_RESET (clears the RX domain registers)
    logic [DATA_LANES-1:0] rx_pin_sample;          //! RX data wires, registered
    logic [65:0] rx_shift_register;                //! the last 66 received bits (before this clock's sample)
    logic [65:0] rx_block_window;                  //! the 66 bits ending with this clock's sample: a block at a block boundary
    logic        rx_header_valid;                  //! rx_block_window starts with a legal sync header (01 or 10)
    logic [6:0]  rx_block_phase_count;             //! clock within the received block (0 .. CLOCKS_PER_BLOCK-1)
    logic        rx_block_boundary;                //! rx_block_window holds a whole block this cycle
    logic        bit_slip_pulse;                   //! hold the block phase for one clock (moves the block boundary)
    logic [7:0]  lock_good_count;                  //! consecutive good headers while hunting
    logic [10:0] lock_window_count;                //! blocks in the current bad-header window while locked
    logic [4:0]  lock_bad_count;                   //! bad headers in the current window while locked
    logic [57:0] rx_descrambler_state;             //! RX descrambler state
    logic        rx_block_write;                   //! write a received block into the clock-crossing FIFO
    logic [65:0] rx_block_write_data;              //! {sync header, descrambled payload} to write
    logic        rx_locked_flag = 1'b0;            //! registered lock flag for the clock crossing (= lock_state is LOCK_LOCKED)
    logic        rx_reset_ack_flag = 1'b1;         //! registered reset acknowledge for the clock crossing (= lock_state is LOCK_RESET)

    // RX -> user_clk
    logic        rx_block_valid;                   //! a received block is available in user_clk (one per cycle)
    logic [65:0] rx_block_data;                    //! {sync header, descrambled payload} of that block
    logic [1:0]  rx_locked_sync;                   //! rx_locked_flag synchroniser into user_clk (cleared in LINK_RESET: no X at start)

    // decoder (user_clk)
    typedef enum logic [2:0] {DECODE_RESET, DECODE_IDLE, DECODE_FRAME, DECODE_DISCARD} decoder_state_e;   //! decoder FSM states
    (* fsm_safe_state = "reset_state" *)
    decoder_state_e decoder_state = DECODE_RESET;  //! decoder FSM current state
    decoder_state_e decoder_next_state;            //! decoder FSM next state (combinational)
    logic        decoder_in_reset;                 //! decoder FSM is in DECODE_RESET (clears the RX outputs and error counters)
    logic [1:0]  rx_block_header;                  //! sync header of the received block
    logic [63:0] rx_block_payload;                 //! payload of the received block
    logic [7:0]  rx_block_type;                    //! control block type (payload[7:0])
    logic        rx_block_is_data;                 //! data block
    logic        rx_block_is_control;              //! control block
    logic        rx_block_is_idle;                 //! IDLE control block
    logic        rx_block_is_fill;                 //! FILL control block
    logic        rx_block_is_end;                  //! END control block
    logic        rx_status_block;                  //! IDLE/FILL block whose three status copies agree
    logic        decode_active;                    //! channel up and a block arrives: the decoder acts on it
    logic        frame_start;                      //! first data block of a frame
    logic        frame_beat;                       //! another data block inside a frame: release the held beat
    logic        frame_end;                        //! END block: release the held beat as the last one
    logic        frame_broken;                     //! unexpected block inside a frame: close it as aborted
    logic        unexpected_block;                 //! neither data nor IDLE between frames
    logic        end_block_crc_ok;                 //! the END block's CRC matches the received frame
    logic [63:0] held_beat;                        //! last received beat, held back until the next block says if it is the last
    logic [31:0] rx_frame_crc;                     //! running CRC of the frame being received
    logic [63:0] rx_tdata_reg;                     //! output register for rx_tdata
    logic [7:0]  rx_tkeep_reg;                     //! output register for rx_tkeep
    logic        rx_tlast_reg;                     //! output register for rx_tlast
    logic        rx_tvalid_reg;                    //! output register for rx_tvalid
    logic [15:0] crc_error_count_reg;              //! output register for crc_error_count
    logic [15:0] block_error_count_reg;            //! output register for block_error_count

    // ---------------- Reset synchronisers ----------------
    snn_reset_synchroniser u_user_reset_synchroniser (   //! rst into user_clk
        .i_clk(i_user_clk),   .i_rst_in(i_rst),             .o_rst_out(user_rst)
    );
    snn_reset_synchroniser u_rx_reset_synchroniser (     //! rx_domain_reset into pin_rx_clk (powers up in reset: a late received clock still gets a reset)
        .i_clk(i_pin_rx_clk), .i_rst_in(rx_domain_reset), .o_rst_out(rx_rst)
    );

    // ---------------- Assigns ----------------
    assign link_reset_request = link_reset_sync[1];
    assign rx_reset_ack       = rx_reset_ack_sync[1];
    assign link_in_reset      = (link_state == LINK_RESET);
    assign tx_in_reset        = (tx_state == TX_RESET);
    assign decoder_in_reset   = (decoder_state == DECODE_RESET);

    // link
    assign peer_status_valid =(peer_link_status != LINK_STATUS_DOWN) && (peer_link_status != LINK_STATUS_ILLEGAL);
    assign link_fault        = link_reset_request || training_watchdog_expired_pulse || !rx_locked || !rx_alive ||
                               !peer_status_valid;
    assign local_link_status = (link_state == LINK_UP)                                     ? LINK_STATUS_UP :
                               (link_state == LINK_WAIT_PEER && rx_locked && rx_alive)     ? LINK_STATUS_LOCKED :
                                                                                             LINK_STATUS_DOWN;
    assign training_watchdog_arm = (link_state == LINK_WAIT_PEER && rx_locked) ||
                                   (link_state == LINK_UP && peer_link_status != LINK_STATUS_UP);

    // TX
    assign block_load       = (serializer_count == 7'(CLOCKS_PER_BLOCK - 1));
    assign tx_sending       = (link_state == LINK_UP) && channel_up_reg;
    assign tx_beat_accepted = block_load && tx_sending && i_tx_tvalid &&
                              (tx_state == TX_IDLE || tx_state == TX_SEND_FRAME);

    // RX (pin_rx_clk)
    assign rx_in_reset       = (lock_state == LOCK_RESET);
    assign rx_block_window   ={rx_pin_sample, rx_shift_register[65:DATA_LANES]};
    assign rx_header_valid   = (rx_block_window[1:0] == HEADER_DATA) || (rx_block_window[1:0] == HEADER_CONTROL);
    assign rx_block_boundary = !bit_slip_pulse && (rx_block_phase_count == 7'(CLOCKS_PER_BLOCK - 1));

    // RX (user_clk)
    // A lock flag is trusted only from an RX domain that is running and out of
    // reset: never while we hold it in reset, never while it acknowledges reset
    // (a stopped received clock leaves the flag frozen; LINK_RETRAIN then waits
    // for the acknowledge, so a stale 1 is never seen outside it).
    assign rx_locked = rx_locked_sync[1] & ~rx_reset_ack & ~rx_domain_reset;

    // decoder
    assign rx_block_header     = rx_block_data[65:64];
    assign rx_block_payload    = rx_block_data[63:0];
    assign rx_block_type       = rx_block_payload[7:0];
    assign rx_block_is_data    = (rx_block_header == HEADER_DATA);
    assign rx_block_is_control = (rx_block_header == HEADER_CONTROL);
    assign rx_block_is_idle    = rx_block_is_control && (rx_block_type == BLOCK_TYPE_IDLE);
    assign rx_block_is_fill    = rx_block_is_control && (rx_block_type == BLOCK_TYPE_FILL);
    assign rx_block_is_end     = rx_block_is_control && (rx_block_type == BLOCK_TYPE_END);
    assign rx_status_block     = rx_block_valid && (rx_block_is_idle || rx_block_is_fill) &&
                                 rx_block_payload[9:8] == rx_block_payload[11:10] &&
                                 rx_block_payload[9:8] == rx_block_payload[13:12];
    assign decode_active       = channel_up_reg && rx_block_valid;
    assign frame_start         = decode_active && decoder_state == DECODE_IDLE  && rx_block_is_data;
    assign unexpected_block    = decode_active && decoder_state == DECODE_IDLE  && !rx_block_is_data && !rx_block_is_idle;
    assign frame_beat          = decode_active && decoder_state == DECODE_FRAME && rx_block_is_data;
    assign frame_end           = decode_active && decoder_state == DECODE_FRAME && rx_block_is_end;
    assign frame_broken        = decode_active && decoder_state == DECODE_FRAME &&
                                 !rx_block_is_data && !rx_block_is_fill && !rx_block_is_end;

    // CRC check of an END block: over the frame's data, then the tkeep byte.
    // Function calls stay in continuous assigns: Icarus re-triggers an
    // always_comb on the function's own local variables and hangs.
    assign end_block_crc_ok = (rx_block_payload[47:16] == crc32_update_64(rx_frame_crc, {56'd0, rx_block_payload[15:8]}));
    // END block CRC: the frame CRC continued over the last beat's tkeep byte
    assign tx_end_crc       = crc32_update_64(tx_frame_crc, {56'd0, tx_last_tkeep});

    // ---------------- FSM: link ----------------
    //! Next-state logic: reset has priority, then the transitions
    always_comb begin : link_next_state_logic
        link_next_state = link_state;
        if (user_rst) link_next_state = LINK_RESET;
        else case (link_state)
            LINK_RESET:     link_next_state = LINK_RETRAIN;            // rst low: start a (re)training
            LINK_RETRAIN:   if (reset_hold_count >= 16'(RESET_HOLD_CYCLES - 1) && !link_reset_request && rx_reset_ack)
                                link_next_state = LINK_WAIT_PEER;      // the RX domain has really been reset
            LINK_WAIT_PEER: if (link_reset_request || training_watchdog_expired_pulse)
                                link_next_state = LINK_RETRAIN;
                            else if (rx_locked && rx_alive && peer_status_valid)
                                link_next_state = LINK_UP;
            LINK_UP:        if (link_fault) link_next_state = LINK_RETRAIN;
            default:        link_next_state = LINK_RESET;              // self-healing
        endcase
    end

    //! State register
    always_ff @(posedge i_user_clk) begin : link_state_register
        link_state <= link_next_state;
    end

    // ---------------- FSM: TX ----------------
    //! Next-state logic: reset has priority; otherwise changes only when a block is loaded
    always_comb begin : tx_next_state_logic
        tx_next_state = tx_state;
        if (user_rst) tx_next_state = TX_RESET;
        else case (tx_state)
            TX_RESET:               tx_next_state = TX_IDLE;
            TX_IDLE, TX_SEND_FRAME: if (block_load) begin
                                        if (!tx_sending)    tx_next_state = TX_IDLE;
                                        else if (i_tx_tvalid && i_tx_tlast) tx_next_state = TX_SEND_END;
                                        else if (i_tx_tvalid) tx_next_state = TX_SEND_FRAME;
                                    end
            TX_SEND_END:            if (block_load) tx_next_state = TX_IDLE;
            default:                tx_next_state = TX_RESET;          // self-healing
        endcase
    end

    //! State register
    always_ff @(posedge i_user_clk) begin : tx_state_register
        tx_state <= tx_next_state;
    end

    // ---------------- FSM: lock (pin_rx_clk) ----------------
    //! Next-state logic: RX domain reset has priority; otherwise acts on whole blocks only
    always_comb begin : lock_next_state_logic
        lock_next_state = lock_state;
        if (rx_rst) lock_next_state = LOCK_RESET;
        else case (lock_state)
            LOCK_RESET:  lock_next_state = LOCK_HUNT;
            LOCK_HUNT:   if (rx_block_boundary && rx_header_valid && lock_good_count >= 8'(LOCK_GOOD_HEADERS - 1))
                             lock_next_state = LOCK_LOCKED;
            LOCK_LOCKED: if (rx_block_boundary && !rx_header_valid && lock_bad_count >= 5'(LOCK_BAD_HEADERS - 1))
                             lock_next_state = LOCK_HUNT;
            default:     lock_next_state = LOCK_RESET;                 // self-healing
        endcase
    end

    //! State register
    always_ff @(posedge i_pin_rx_clk) begin : lock_state_register
        lock_state <= lock_next_state;
    end

    // ---------------- FSM: decoder ----------------
    //! Next-state logic: reset has priority; one step per received block; channel down -> idle
    always_comb begin : decoder_next_state_logic
        decoder_next_state = decoder_state;
        if (user_rst) decoder_next_state = DECODE_RESET;
        else case (decoder_state)
            DECODE_RESET:   decoder_next_state = DECODE_IDLE;
            DECODE_IDLE:    if (frame_start) decoder_next_state = DECODE_FRAME;
            DECODE_FRAME:   if (!channel_up_reg)  decoder_next_state = DECODE_IDLE;
                            else if (frame_end)   decoder_next_state = DECODE_IDLE;
                            else if (frame_broken && rx_block_is_idle) decoder_next_state = DECODE_IDLE;
                            else if (frame_broken) decoder_next_state = DECODE_DISCARD;
            DECODE_DISCARD: if (!channel_up_reg || (rx_block_valid && (rx_block_is_end || rx_block_is_idle)))
                                decoder_next_state = DECODE_IDLE;
            default:        decoder_next_state = DECODE_RESET;         // self-healing
        endcase
    end

    //! State register
    always_ff @(posedge i_user_clk) begin : decoder_state_register
        decoder_state <= decoder_next_state;
    end

    // ---------------- State outputs: user_clk synchronisers ----------------
    //! link_reset synchroniser (cleared in LINK_RESET so it never starts as X)
    always_ff @(posedge i_user_clk) begin : link_reset_synchroniser
        if (link_in_reset) link_reset_sync <= 2'b00;
        else               link_reset_sync <= {link_reset_sync[0], i_link_reset};
    end

    //! RX domain reset acknowledge synchroniser (cleared in LINK_RESET: LINK_RETRAIN waits for a fresh acknowledge)
    always_ff @(posedge i_user_clk) begin : rx_reset_ack_synchroniser
        if (link_in_reset) rx_reset_ack_sync <= 2'b00;
        else               rx_reset_ack_sync <= {rx_reset_ack_sync[0], rx_reset_ack_flag};
    end

    // ---------------- State outputs: link control ----------------
    //! LINK_RETRAIN hold counter: counts while staying in LINK_RETRAIN, else 0
    always_ff @(posedge i_user_clk) begin : reset_hold_counter
        if (link_state == LINK_RETRAIN && link_next_state == LINK_RETRAIN) begin
            if (reset_hold_count < 16'hFFFF) reset_hold_count <= reset_hold_count + 1'b1;
        end else
            reset_hold_count <= '0;
    end

    //! RX domain reset level: high while the link FSM is (or stays) in LINK_RESET / LINK_RETRAIN,
    //! released on the edge the FSM leaves LINK_RETRAIN. A flip-flop, so the level crossing into
    //! pin_rx_clk is glitch-free; powers up high.
    always_ff @(posedge i_user_clk) begin : rx_domain_reset_control
        rx_domain_reset <= (link_next_state != LINK_WAIT_PEER) && (link_next_state != LINK_UP);
    end

    //! Receive activity: set by every block, cleared by the alive watchdog or the RX domain reset
    always_ff @(posedge i_user_clk) begin : receive_activity
        if (link_in_reset || rx_domain_reset)  rx_alive <= 1'b0;
        else if (rx_block_valid)               rx_alive <= 1'b1;
        else if (alive_watchdog_expired_pulse) rx_alive <= 1'b0;
    end

    //! Peer link status: taken from IDLE/FILL blocks whose three copies agree
    always_ff @(posedge i_user_clk) begin : peer_link_status_register
        if (link_in_reset || rx_domain_reset)  peer_link_status <= LINK_STATUS_DOWN;
        else if (rx_status_block)              peer_link_status <= rx_block_payload[9:8];
        else if (alive_watchdog_expired_pulse) peer_link_status <= LINK_STATUS_DOWN;
    end

    // ---------------- State outputs: watchdogs ----------------
    //! Training watchdog: locked, but the bring-up handshake does not finish
    snn_progress_watchdog #(.COUNT_WIDTH(32)) u_training_watchdog (
        .i_clk          (i_user_clk),
        .i_rst          (user_rst),
        .i_limit_cycles (32'(TRAINING_TIMEOUT_CYCLES)),
        .i_arm          (training_watchdog_arm),
        .i_progress     (1'b0),
        .o_expired_pulse(training_watchdog_expired_pulse)
    );

    //! Alive watchdog: blocks were arriving and stopped
    snn_progress_watchdog #(.COUNT_WIDTH(32)) u_alive_watchdog (
        .i_clk          (i_user_clk),
        .i_rst          (user_rst),
        .i_limit_cycles (32'(ALIVE_TIMEOUT_CYCLES)),
        .i_arm          (rx_alive),
        .i_progress     (rx_block_valid),
        .o_expired_pulse(alive_watchdog_expired_pulse)
    );

    // ---------------- State outputs: TX block builder ----------------
    //! Next block: IDLE (with our link status), DATA, FILL or END
    always_comb begin : tx_block_builder
        tx_block_header  = HEADER_CONTROL;
        tx_block_payload = {50'd0, local_link_status, local_link_status, local_link_status, BLOCK_TYPE_IDLE};
        if (tx_sending) begin
            case (tx_state)
                TX_IDLE, TX_SEND_FRAME: begin
                    if (i_tx_tvalid) begin
                        tx_block_header  = HEADER_DATA;
                        tx_block_payload = i_tx_tdata;
                    end else if (tx_state == TX_SEND_FRAME) begin
                        tx_block_payload = {50'd0, local_link_status, local_link_status, local_link_status, BLOCK_TYPE_FILL};
                    end
                end
                TX_SEND_END:
                    tx_block_payload = {16'd0, tx_end_crc, tx_last_tkeep, BLOCK_TYPE_END};
                default: ;
            endcase
        end
    end

    //! TX frame CRC and last tkeep: updated per accepted beat, restarted after END or when not sending; cleared in TX_RESET
    always_ff @(posedge i_user_clk) begin : tx_frame_crc_register
        if (tx_in_reset) begin
            tx_frame_crc  <= CRC_INIT;
            tx_last_tkeep <= 8'hFF;
        end else if (block_load) begin
            if (tx_beat_accepted) begin
                tx_frame_crc <= crc32_update_64(tx_frame_crc, i_tx_tdata);
                if (i_tx_tlast) tx_last_tkeep <= i_tx_tkeep;
            end else if (!tx_sending || (tx_state != TX_IDLE && tx_state != TX_SEND_FRAME)) begin
                tx_frame_crc <= CRC_INIT;
            end
        end
    end

    //! Up-status handshake: set once a block announcing status 2 has been sent; cleared outside LINK_UP (also in LINK_RESET)
    always_ff @(posedge i_user_clk) begin : up_status_sent_register
        if (link_state != LINK_UP)
            up_status_sent <= 1'b0;
        else if (block_load && tx_block_header == HEADER_CONTROL &&
                 (tx_block_payload[7:0] == BLOCK_TYPE_IDLE || tx_block_payload[7:0] == BLOCK_TYPE_FILL) &&
                 tx_block_payload[9:8] == LINK_STATUS_UP)
            up_status_sent <= 1'b1;
    end

    // ---------------- State outputs: TX scrambler and serializer ----------------
    //! Scrambler and serializer: shifts DATA_LANES bits out per clock, loads a scrambled block every
    //! CLOCKS_PER_BLOCK clocks (the scrambler runs only on a load, in this block, to keep simulation fast);
    //! cleared in TX_RESET
    always_ff @(posedge i_user_clk) begin : tx_serializer
        logic [121:0] tx_scrambler_result;         // {next scrambler state, scrambled payload}
        if (tx_in_reset) begin
            serializer_count   <= '0;
            tx_shift_register  <= '0;
            tx_scrambler_state <= TX_SCRAMBLER_SEED;
        end else if (block_load) begin
            tx_scrambler_result = scramble_64(tx_scrambler_state, tx_block_payload);
            serializer_count   <= '0;
            tx_shift_register  <= {tx_scrambler_result[63:0], tx_block_header};
            tx_scrambler_state <= tx_scrambler_result[121:64];
        end else begin
            serializer_count   <= serializer_count + 1'b1;
            tx_shift_register  <= tx_shift_register >> DATA_LANES;
        end
    end

    // ---------------- State outputs: RX capture and block lock (pin_rx_clk) ----------------
    //! Pin capture and the 66-bit receive shift register (data only, no reset)
    always_ff @(posedge i_pin_rx_clk) begin : rx_capture
        rx_pin_sample     <= i_pin_rx_data;
        rx_shift_register <= rx_block_window;
    end

    //! Block phase: counts clocks within a block; a bit slip holds it for one clock; cleared in LOCK_RESET
    always_ff @(posedge i_pin_rx_clk) begin : rx_block_phase_counter
        if (rx_in_reset)                                                rx_block_phase_count <= '0;
        else if (bit_slip_pulse)                                        rx_block_phase_count <= rx_block_phase_count;
        else if (rx_block_phase_count == 7'(CLOCKS_PER_BLOCK - 1))      rx_block_phase_count <= '0;
        else                                                            rx_block_phase_count <= rx_block_phase_count + 1'b1;
    end

    //! Bit slip: while hunting, every header that is not good moves the block boundary by one clock.
    //! Written as if/else on purpose: an unknown (X) window after reset counts as bad and slips.
    //! Never slips in LOCK_RESET (only in LOCK_HUNT).
    always_ff @(posedge i_pin_rx_clk) begin : rx_bit_slip
        bit_slip_pulse <= 1'b0;
        if (rx_block_boundary && lock_state == LOCK_HUNT) begin
            if (rx_header_valid) bit_slip_pulse <= 1'b0;
            else                 bit_slip_pulse <= 1'b1;
        end
    end

    //! Lock counters: good headers while hunting, bad headers per window while locked; cleared in LOCK_RESET
    always_ff @(posedge i_pin_rx_clk) begin : lock_counters
        case (lock_state)
            LOCK_RESET: begin
                lock_good_count   <= '0;
                lock_window_count <= '0;
                lock_bad_count    <= '0;
            end
            LOCK_HUNT: if (rx_block_boundary) begin
                if (rx_header_valid) begin
                    if (lock_next_state == LOCK_LOCKED) begin
                        lock_window_count <= '0;
                        lock_bad_count    <= '0;
                    end else begin
                        lock_good_count   <= lock_good_count + 1'b1;
                    end
                end else begin
                    lock_good_count <= '0;         // also for an unknown (X) window after reset
                end
            end
            LOCK_LOCKED: if (rx_block_boundary) begin
                if (lock_next_state == LOCK_HUNT)           lock_good_count <= '0;
                else if (lock_window_count >= 11'(LOCK_WINDOW_BLOCKS - 1)) begin
                    lock_window_count <= '0;
                    lock_bad_count    <= '0;
                end else begin
                    lock_window_count <= lock_window_count + 1'b1;
                    if (!rx_header_valid) lock_bad_count <= lock_bad_count + 1'b1;
                end
            end
            default: lock_good_count <= '0;
        endcase
    end

    //! Descrambler (runs on every block) and the block write into the clock-crossing FIFO (when locked);
    //! descrambler cleared in LOCK_RESET
    always_ff @(posedge i_pin_rx_clk) begin : rx_descrambler
        logic [121:0] descrambler_result;          // {next descrambler state, descrambled payload}
        rx_block_write <= 1'b0;
        if (rx_in_reset) begin
            rx_descrambler_state <= '0;
        end else if (rx_block_boundary) begin
            descrambler_result   = descramble_64(rx_descrambler_state, rx_block_window[65:2]);
            rx_descrambler_state <= descrambler_result[121:64];
            if (lock_state == LOCK_LOCKED) begin
                rx_block_write      <= 1'b1;
                rx_block_write_data <= {rx_block_window[1:0], descrambler_result[63:0]};
            end
        end
    end

    //! Flags for the clock crossing, registered from the lock FSM's next state (same timing as lock_state):
    //! lock flag (0 in LOCK_RESET, powers up 0) and reset acknowledge (1 exactly in LOCK_RESET, powers up 1:
    //! a domain that never had a clock is still in its power-up reset state)
    always_ff @(posedge i_pin_rx_clk) begin : rx_flag_registers
        rx_locked_flag    <= (lock_next_state == LOCK_LOCKED);
        rx_reset_ack_flag <= (lock_next_state == LOCK_RESET);
    end

    // ---------------- State outputs: RX clock crossing ----------------
    //! Received blocks -> user_clk (never full: user_clk reads every cycle and is at least as fast).
    //! Its write side synchronises rx_domain_reset into pin_rx_clk exactly like u_rx_reset_synchroniser
    //! (same input, same clock, same depth), so the FIFO write side is in reset whenever rx_reset_ack says so.
    snn_dual_clock_fifo #(.DATA_WIDTH(66), .ADDR_WIDTH(4)) u_rx_block_fifo (
        .i_rst                 (rx_domain_reset),
        .i_write_clk           (i_pin_rx_clk),
        .i_write_enable        (rx_block_write),
        .i_write_data          (rx_block_write_data),
        .o_write_full          (),
        .o_write_side_read_ptr (),
        .o_write_side_write_ptr(),
        .i_read_clk            (i_user_clk),
        .o_read_valid          (rx_block_valid),
        .o_read_data           (rx_block_data),
        .i_read_ready          (1'b1)
    );

    //! Lock flag synchroniser into user_clk (cleared in LINK_RESET so it never starts as X)
    always_ff @(posedge i_user_clk) begin : rx_locked_synchroniser
        if (link_in_reset) rx_locked_sync <= 2'b00;
        else               rx_locked_sync <= {rx_locked_sync[0], rx_locked_flag};
    end

    // ---------------- State outputs: decoder ----------------
    //! Held beat: every data block of a frame is held until the next block arrives
    always_ff @(posedge i_user_clk) begin : held_beat_register
        if (frame_start || frame_beat) held_beat <= rx_block_payload;
    end

    //! RX frame CRC: restarted on a new frame, END, a broken frame, channel down or DECODE_RESET
    always_ff @(posedge i_user_clk) begin : rx_frame_crc_register
        if (decoder_in_reset || !channel_up_reg) rx_frame_crc <= CRC_INIT;
        else if (frame_start)               rx_frame_crc <= crc32_update_64(CRC_INIT, rx_block_payload);
        else if (frame_beat)                rx_frame_crc <= crc32_update_64(rx_frame_crc, rx_block_payload);
        else if (frame_end || frame_broken) rx_frame_crc <= CRC_INIT;
    end

    // ---------------- Outputs ----------------
    //! Link outputs: channel_up and the retrain counter; cleared in LINK_RESET
    always_ff @(posedge i_user_clk) begin : link_output_registers
        if (link_in_reset) begin
            channel_up_reg    <= 1'b0;
            retrain_count_reg <= '0;
        end else begin
            channel_up_reg <= (link_state == LINK_UP) && up_status_sent && (peer_link_status == LINK_STATUS_UP) &&
                              !link_reset_request && rx_locked && rx_alive;
            if ((link_state == LINK_WAIT_PEER || link_state == LINK_UP) && link_next_state == LINK_RETRAIN)
                retrain_count_reg <= retrain_count_reg + 1'b1;
        end
    end

    //! RX user interface: held beat out on the next data block (tlast on END), aborted marker on errors;
    //! cleared in DECODE_RESET
    always_ff @(posedge i_user_clk) begin : rx_output_registers
        rx_tvalid_reg <= !decoder_in_reset && (frame_beat || frame_end || frame_broken);
        if (decoder_in_reset) begin
            rx_tdata_reg <= '0;
            rx_tkeep_reg <= 8'hFF;
            rx_tlast_reg <= 1'b0;
        end else if (frame_beat) begin
            rx_tdata_reg <= held_beat;
            rx_tkeep_reg <= 8'hFF;
            rx_tlast_reg <= 1'b0;
        end else if (frame_end) begin
            rx_tdata_reg <= held_beat;
            rx_tkeep_reg <= end_block_crc_ok ? rx_block_payload[15:8] : ABORT_TKEEP;
            rx_tlast_reg <= 1'b1;
        end else if (frame_broken) begin
            rx_tdata_reg <= held_beat;
            rx_tkeep_reg <= ABORT_TKEEP;
            rx_tlast_reg <= 1'b1;
        end
    end

    //! Error counters: CRC mismatches and unexpected blocks; cleared in DECODE_RESET
    always_ff @(posedge i_user_clk) begin : error_counters
        if (decoder_in_reset) begin
            crc_error_count_reg   <= '0;
            block_error_count_reg <= '0;
        end else begin
            if (frame_end && !end_block_crc_ok)       crc_error_count_reg   <= crc_error_count_reg + 1'b1;
            if (unexpected_block || frame_broken)     block_error_count_reg <= block_error_count_reg + 1'b1;
        end
    end

    // ---------------- Final assigns ----------------
    assign o_channel_up        = channel_up_reg;
    assign o_retrain_count     = retrain_count_reg;
    assign o_rx_tdata          = rx_tdata_reg;
    assign o_rx_tkeep          = rx_tkeep_reg;
    assign o_rx_tlast          = rx_tlast_reg;
    assign o_rx_tvalid         = rx_tvalid_reg;
    assign o_crc_error_count   = crc_error_count_reg;
    assign o_block_error_count = block_error_count_reg;
    assign o_status_peer_link  = peer_link_status;           // a register
    assign o_pin_tx_data       = tx_shift_register[DATA_LANES-1:0];   // flip-flops
    // Combinational on purpose (Aurora protocol): tready must mark the exact
    // cycle a beat goes into a block (block_load). channel_up_reg, the
    // serializer count and tx_state are all flip-flops.
    assign o_tx_tready         = block_load && channel_up_reg && (tx_state == TX_IDLE || tx_state == TX_SEND_FRAME);
    // AND of three flip-flops: lock flag after the synchroniser, gated by the RX domain reset and its acknowledge
    assign o_status_rx_locked  = rx_locked;
    // OR of two registered watchdog pulses
    assign o_watchdog_expired_pulse = alive_watchdog_expired_pulse | training_watchdog_expired_pulse;
endmodule
