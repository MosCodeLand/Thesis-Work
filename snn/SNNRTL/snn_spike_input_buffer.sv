`timescale 1ns/1ps
//! snn_spike_input_buffer - whole-frame spike buffer in front of the synapse accumulator.
//!
//! Takes the core_in stream of snn_node_controller (PKT_SPIKE frames, header
//! included), drops the header and stores the payload beats. Each beat is
//! tagged with the accumulator bank its spikes belong to:
//!   TAG_BANK_0 / TAG_BANK_1  spikes of timestep t go to bank (t + 1) mod 2, the bank
//!                            the core reads in timestep t + 1
//!   TAG_PERSISTENT           header.flags[FLAG_PERSISTENT]: static input, every timestep
//! A frame becomes visible to the reader only when its last beat arrives
//! without an error (tuser = 0): an aborted frame (tuser = 1 on the last beat)
//! is rolled back as if it never arrived, so no partial spike set is ever used.
//! Frames that are not PKT_SPIKE are dropped.
//!
//! Read side: o_beat_available = committed beats waiting. i_beat_pop takes one;
//! o_beat_data / o_beat_tag show it one clock later and hold until the next pop.
//! o_pending[tag] = committed beats of that tag not yet popped.
//!
//! i_flush (core clear) drops every committed beat not yet popped: a clear discards
//! all spikes received before it. The node controller delivers weight writes and
//! spike frames in order, so no frame is half-received when a clear arrives.
//!
//! The buffer needs room for one whole frame (DEPTH_BEATS >= 256): a frame is
//! only committed once complete, so a smaller buffer could never accept it.
//!
//! Frame FSM (frame_state):
//!   FRAME_RESET    held while i_rst is high; pointers and counts cleared
//!   FRAME_HEADER   waiting for a header beat
//!   FRAME_PAYLOAD  storing payload beats of a PKT_SPIKE frame
//!   FRAME_DISCARD  dropping the rest of a frame that is not PKT_SPIKE
//! It waits only on core_in, which the node controller always completes
//! (or terminates with tuser), so it needs no watchdog.
module snn_spike_input_buffer import snn_pkg::*; #(
    parameter int  DEPTH_BEATS = 512,                               //! payload beats stored (>= 256, power of 2)
    localparam int POINTER_WIDTH = $clog2(DEPTH_BEATS)              //! buffer address bits
)(
    // ---------------- I/O ----------------
    input  logic        i_clk,                                      //! clock
    input  logic        i_rst,                                      //! synchronous reset, active high
    input  logic [63:0] i_core_in_tdata,                            //! spike frames: beat data
    input  logic        i_core_in_tlast,                            //! spike frames: last beat
    input  logic        i_core_in_tuser,                            //! spike frames: 1 on the last beat = aborted
    input  logic        i_core_in_tvalid,                           //! spike frames: beat valid
    output logic        o_core_in_tready,                           //! spike frames: beat accepted
    output logic        o_beat_available,                           //! committed beats are waiting
    input  logic        i_beat_pop,                                 //! take the next beat (needs o_beat_available)
    input  logic        i_flush,                                    //! drop every committed beat not yet popped (core clear)
    output logic [63:0] o_beat_data,                                //! popped beat: two spike entries (one clock after the pop)
    output logic [1:0]  o_beat_tag,                                 //! popped beat: TAG_BANK_0 / TAG_BANK_1 / TAG_PERSISTENT
    output logic [2:0]  o_pending,                                  //! per tag: committed beats not yet popped
    output logic [15:0] o_dropped_frame_count                       //! aborted or non-spike frames dropped (wraps)
);
    // ---------------- Signals ----------------
    localparam logic [1:0] TAG_BANK_0     = 2'd0;                   //! accumulator bank 0
    localparam logic [1:0] TAG_BANK_1     = 2'd1;                   //! accumulator bank 1
    localparam logic [1:0] TAG_PERSISTENT = 2'd2;                   //! persistent accumulator

    typedef enum logic [1:0] {FRAME_RESET, FRAME_HEADER, FRAME_PAYLOAD, FRAME_DISCARD} frame_state_e;  //! frame FSM states
    (* fsm_safe_state = "reset_state" *)
    frame_state_e frame_state = FRAME_RESET;                        //! frame FSM current state
    frame_state_e frame_next_state;                                 //! frame FSM next state (combinational)
    logic         frame_in_reset;                                   //! FSM is in FRAME_RESET

    snn_hdr_t                 header;                               //! i_core_in_tdata seen as a header
    logic                     beat_taken;                           //! core_in handshake this clock
    logic                     buffer_full;                          //! no room for another beat
    logic [POINTER_WIDTH:0]   write_pointer;                        //! next free slot (speculative, current frame)
    logic [POINTER_WIDTH:0]   commit_pointer;                       //! end of the committed beats
    logic [POINTER_WIDTH:0]   read_pointer;                         //! next beat to pop
    logic [1:0]               frame_tag;                            //! tag of the frame being stored
    logic [POINTER_WIDTH:0]   frame_beats;                          //! beats stored of the current frame
    logic                     store_beat;                           //! write the current beat into the buffer
    logic                     commit_frame;                         //! last beat arrived clean: commit
    logic                     abort_frame;                          //! last beat arrived with tuser: roll back
    logic                     popped_last_clock;                    //! a beat was popped last clock (its tag is on o_beat_tag)
    logic [POINTER_WIDTH:0]   pending_count [3];                    //! per tag: committed, not popped
    logic [65:0]              read_word;                            //! buffer read data {tag, beat}
    logic [15:0]              dropped_frame_count_reg;              //! output register for o_dropped_frame_count

    // ---------------- Assigns ----------------
    assign frame_in_reset = (frame_state == FRAME_RESET);
    assign header         = i_core_in_tdata;
    assign buffer_full    = (write_pointer - read_pointer) >= (POINTER_WIDTH+1)'(DEPTH_BEATS);
    assign beat_taken     = i_core_in_tvalid && o_core_in_tready;
    assign store_beat     = beat_taken && frame_state == FRAME_PAYLOAD && !i_core_in_tuser;
    assign commit_frame   = beat_taken && frame_state == FRAME_PAYLOAD && i_core_in_tlast && !i_core_in_tuser;
    assign abort_frame    = beat_taken && frame_state == FRAME_PAYLOAD && i_core_in_tlast && i_core_in_tuser;

    // ---------------- Storage ----------------
    snn_simple_dual_port_ram #(.DATA_WIDTH(66), .DEPTH(DEPTH_BEATS)) u_beat_ram (
        .i_clk           (i_clk),
        .i_write_enable  (store_beat),
        .i_write_address (write_pointer[POINTER_WIDTH-1:0]),
        .i_write_data    ({frame_tag, i_core_in_tdata}),
        .i_read_enable   (i_beat_pop && o_beat_available),
        .i_read_address  (read_pointer[POINTER_WIDTH-1:0]),
        .o_read_data     (read_word)
    );

    // ---------------- FSM: frame ----------------
    //! Next-state logic: stay by default; reset has priority, then the transitions
    always_comb begin : frame_next_state_logic
        frame_next_state = frame_state;
        if (i_rst) frame_next_state = FRAME_RESET;
        else case (frame_state)
            FRAME_RESET:  frame_next_state = FRAME_HEADER;
            FRAME_HEADER:
                if (beat_taken && !i_core_in_tlast) begin
                    if (header.ptype == PKT_SPIKE) frame_next_state = FRAME_PAYLOAD;
                    else                           frame_next_state = FRAME_DISCARD;
                end
            FRAME_PAYLOAD: if (beat_taken && i_core_in_tlast) frame_next_state = FRAME_HEADER;
            FRAME_DISCARD: if (beat_taken && i_core_in_tlast) frame_next_state = FRAME_HEADER;
            default:       frame_next_state = FRAME_RESET;   // self-healing
        endcase
    end

    //! Frame state register (no reset branch: reset is a state)
    always_ff @(posedge i_clk) begin : frame_state_register
        frame_state <= frame_next_state;
    end

    // ---------------- State outputs: write side ----------------
    //! Frame tag from the header; speculative write pointer, commit and roll-back
    always_ff @(posedge i_clk) begin : write_side
        if (frame_in_reset) begin
            frame_tag      <= TAG_BANK_0;
            write_pointer  <= '0;
            commit_pointer <= '0;
            frame_beats    <= '0;
        end else begin
            if (frame_state == FRAME_HEADER && beat_taken) begin
                frame_tag   <= header.flags[FLAG_PERSISTENT] ? TAG_PERSISTENT : {1'b0, ~header.arg[0]};
                frame_beats <= '0;
            end
            if (store_beat) begin
                write_pointer <= write_pointer + 1'b1;
                frame_beats   <= frame_beats + 1'b1;
            end
            if (commit_frame) commit_pointer <= write_pointer + 1'b1;
            if (abort_frame)  write_pointer  <= commit_pointer;
        end
    end

    // ---------------- State outputs: read side ----------------
    //! Read pointer and per-tag pending counts (popped beats leave the count once their tag is known)
    always_ff @(posedge i_clk) begin : read_side
        if (frame_in_reset) begin
            read_pointer      <= '0;
            popped_last_clock <= 1'b0;
            for (int tag = 0; tag < 3; tag++) pending_count[tag] <= '0;
        end else begin
            if (i_flush) begin
                popped_last_clock <= 1'b0;
                read_pointer      <= commit_pointer;
                for (int tag = 0; tag < 3; tag++) pending_count[tag] <= '0;
            end else begin
                popped_last_clock <= i_beat_pop && o_beat_available;
                if (i_beat_pop && o_beat_available) read_pointer <= read_pointer + 1'b1;
                for (int tag = 0; tag < 3; tag++)
                    pending_count[tag] <= pending_count[tag]
                                          + ((commit_frame && frame_tag == 2'(tag)) ? frame_beats + 1'b1 : '0)
                                          - ((popped_last_clock && read_word[65:64] == 2'(tag)) ? 1'b1 : '0);
            end
        end
    end

    // ---------------- Outputs ----------------
    //! Output register: dropped frame counter
    always_ff @(posedge i_clk) begin : output_registers
        if (frame_in_reset) dropped_frame_count_reg <= '0;
        else if (abort_frame || (frame_state == FRAME_HEADER && beat_taken && !i_core_in_tlast && header.ptype != PKT_SPIKE))
            dropped_frame_count_reg <= dropped_frame_count_reg + 1'b1;
    end

    // ---------------- Final assigns ----------------
    // tready is combinational: it must follow buffer space in the same clock
    assign o_core_in_tready      = !frame_in_reset && !(frame_state == FRAME_PAYLOAD && buffer_full && !i_core_in_tuser);
    assign o_beat_available      = (read_pointer != commit_pointer);
    assign o_beat_data           = read_word[63:0];
    assign o_beat_tag            = read_word[65:64];
    assign o_pending             = {pending_count[2] != '0, pending_count[1] != '0, pending_count[0] != '0};
    assign o_dropped_frame_count = dropped_frame_count_reg;
endmodule
