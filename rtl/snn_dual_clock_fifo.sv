// ---------------------------------------------------------------------------
// snn_dual_clock_fifo - asynchronous (two-clock) FIFO
// ---------------------------------------------------------------------------
//! Dual-clock FIFO with Gray-code pointers (memory is BRAM inferable).
//!
//! - First-word-fall-through output with a registered read
//!   (read_valid / read_ready handshake).
//! - PACKET_MODE = 1: the read side only sees a frame's beats once its last
//!   beat (write_data[LAST_FLAG_BIT] = 1) is written, so a frame never stalls
//!   mid-way waiting on the writer. The credit-based link layer relies on this
//!   to stay deadlock-free. Frames must be <= 2**ADDR_WIDTH beats in this mode.
//! - write_side_read_ptr is the read pointer synchronised into the write
//!   domain, so a receiver can work out freed space for credit return.
//!
//! Pointers are ADDR_WIDTH+1 bits (binary, the extra MSB tells full from
//! empty). The write side publishes a "commit" pointer to the read side: in
//! streaming mode it follows the write pointer, in packet mode it trails it
//! up to the end of the last complete frame.
//!
//! Resets are fully synchronous. rst may come from any clock domain; it is
//! brought into each side by an snn_reset_synchroniser. Hold it for several
//! slow-clock cycles.
//!
//! Each side has a two-state FSM: <SIDE>_RESET (pointers cleared, write_full
//! high / read_valid low) and <SIDE>_RUN. A side sits in <SIDE>_RESET for as
//! long as its synchronised reset is high.
`timescale 1ns/1ps
module snn_dual_clock_fifo #(
    parameter int DATA_WIDTH    = 64,                    //! bits per FIFO word
    parameter int ADDR_WIDTH    = 9,                     //! log2 of the depth (depth = 2**ADDR_WIDTH words)
    parameter bit PACKET_MODE   = 1'b0,                  //! 1 = release only complete frames to the read side
    parameter int LAST_FLAG_BIT = 0                      //! bit of write_data that marks a frame's last beat (PACKET_MODE only)
)(
    // ---------------- I/O ----------------
    input  logic                  i_rst,                   //! reset level for both sides, any clock domain, active high
    // write side
    input  logic                  i_write_clk,             //! write-domain clock
    input  logic                  i_write_enable,          //! write write_data this cycle (ignored while write_full)
    input  logic [DATA_WIDTH-1:0] i_write_data,            //! word to write
    output logic                  o_write_full,            //! 1 = FIFO full (or write domain in reset), writes are dropped
    output logic [ADDR_WIDTH:0]   o_write_side_read_ptr,   //! read pointer (binary) synchronised into the write domain
    output logic [ADDR_WIDTH:0]   o_write_side_write_ptr,  //! write pointer (binary), write domain
    // read side
    input  logic                  i_read_clk,              //! read-domain clock
    output logic                  o_read_valid,            //! read_data holds a valid word
    output logic [DATA_WIDTH-1:0] o_read_data,             //! head word (first-word-fall-through)
    input  logic                  i_read_ready             //! consumer takes read_data when read_valid
);
    // ---------------- Signals ----------------
    localparam int DEPTH = 1 << ADDR_WIDTH;              //! FIFO depth in words

    //! Binary to Gray code
    function automatic logic [ADDR_WIDTH:0] binary_to_gray(input logic [ADDR_WIDTH:0] binary);
        return binary ^ (binary >> 1);
    endfunction

    //! Gray code to binary
    function automatic logic [ADDR_WIDTH:0] gray_to_binary(input logic [ADDR_WIDTH:0] gray);
        logic [ADDR_WIDTH:0] binary;
        binary[ADDR_WIDTH] = gray[ADDR_WIDTH];
        for (int i = ADDR_WIDTH - 1; i >= 0; i--) binary[i] = binary[i+1] ^ gray[i];
        return binary;
    endfunction

    logic [DATA_WIDTH-1:0] memory [DEPTH];               //! FIFO storage, written in the write domain, read in the read domain

    // per-side reset FSMs
    typedef enum logic {WRITE_SIDE_RESET, WRITE_SIDE_RUN} write_side_state_e;   //! write-side FSM states
    typedef enum logic {READ_SIDE_RESET,  READ_SIDE_RUN}  read_side_state_e;    //! read-side FSM states
    (* fsm_safe_state = "reset_state" *)
    write_side_state_e write_side_state = WRITE_SIDE_RESET;  //! write-side FSM current state
    write_side_state_e write_side_next_state;                //! write-side FSM next state (combinational)
    (* fsm_safe_state = "reset_state" *)
    read_side_state_e  read_side_state = READ_SIDE_RESET;    //! read-side FSM current state
    read_side_state_e  read_side_next_state;                 //! read-side FSM next state (combinational)
    logic       write_rst;                               //! rst synchronised into the write domain
    logic       read_rst;                                //! rst synchronised into the read domain
    logic       write_side_in_reset;                     //! write side is in WRITE_SIDE_RESET
    logic       read_side_in_reset;                      //! read side is in READ_SIDE_RESET

    // write domain
    logic [ADDR_WIDTH:0] write_ptr_binary;               //! write pointer, binary
    logic [ADDR_WIDTH:0] commit_ptr_binary;              //! commit pointer (end of the data the reader may see), binary
    logic [ADDR_WIDTH:0] commit_target_ptr;              //! packet mode: pointer just past the last complete frame
    logic [ADDR_WIDTH:0] commit_ptr_gray;                //! commit pointer, Gray code, registered for the crossing
    (* ASYNC_REG = "TRUE" *)
    logic [ADDR_WIDTH:0] read_ptr_gray_sync_stage1;      //! read pointer Gray code, synchroniser stage 1 (write domain)
    (* ASYNC_REG = "TRUE" *)
    logic [ADDR_WIDTH:0] read_ptr_gray_sync_stage2;      //! read pointer Gray code, synchroniser stage 2 (write domain)
    logic [ADDR_WIDTH:0] synced_read_ptr_binary;         //! synchronised read pointer, binary (write domain)
    logic                pointers_full;                  //! write pointer is one full lap ahead of the synchronised read pointer
    logic                write_accept;                   //! a word is written this cycle

    // read domain
    logic [ADDR_WIDTH:0] read_ptr_binary;                //! read pointer, binary
    logic [ADDR_WIDTH:0] read_ptr_gray;                  //! read pointer, Gray code, registered for the crossing
    (* ASYNC_REG = "TRUE" *)
    logic [ADDR_WIDTH:0] commit_ptr_gray_sync_stage1;    //! commit pointer Gray code, synchroniser stage 1 (read domain)
    (* ASYNC_REG = "TRUE" *)
    logic [ADDR_WIDTH:0] commit_ptr_gray_sync_stage2;    //! commit pointer Gray code, synchroniser stage 2 (read domain)
    logic [ADDR_WIDTH:0] synced_commit_ptr_binary;       //! synchronised commit pointer, binary (read domain)
    logic                empty;                          //! no committed word left to read
    logic                read_load;                      //! move the next word into the output register this cycle
    logic                read_valid_reg;                 //! output register for read_valid
    logic [DATA_WIDTH-1:0] read_data_reg;                //! output register for read_data

    // ---------------- Reset synchronisers ----------------
    snn_reset_synchroniser u_write_reset_synchroniser (   //! rst into the write domain
        .i_clk(i_write_clk), .i_rst_in(i_rst), .o_rst_out(write_rst)
    );
    snn_reset_synchroniser u_read_reset_synchroniser (    //! rst into the read domain
        .i_clk(i_read_clk),  .i_rst_in(i_rst), .o_rst_out(read_rst)
    );

    // ---------------- Assigns ----------------
    assign write_side_in_reset = (write_side_state == WRITE_SIDE_RESET);
    assign read_side_in_reset  = (read_side_state  == READ_SIDE_RESET);

    // write domain
    assign synced_read_ptr_binary = gray_to_binary(read_ptr_gray_sync_stage2);
    assign pointers_full = (write_ptr_binary[ADDR_WIDTH] != synced_read_ptr_binary[ADDR_WIDTH]) &&
                           (write_ptr_binary[ADDR_WIDTH-1:0] == synced_read_ptr_binary[ADDR_WIDTH-1:0]);
    assign write_accept  = i_write_enable & ~o_write_full;

    // read domain
    assign synced_commit_ptr_binary = gray_to_binary(commit_ptr_gray_sync_stage2);
    assign empty     = (read_ptr_binary == synced_commit_ptr_binary);
    assign read_load = ~empty & (~read_valid_reg | i_read_ready) & ~read_side_in_reset;

    // ---------------- FSM: write side ----------------
    //! Next-state logic: stay by default; reset has priority, then the transitions
    always_comb begin : write_side_next_state_logic
        write_side_next_state = write_side_state;
        if (write_rst) write_side_next_state = WRITE_SIDE_RESET;
        else case (write_side_state)
            WRITE_SIDE_RESET: write_side_next_state = WRITE_SIDE_RUN;
            WRITE_SIDE_RUN:   write_side_next_state = WRITE_SIDE_RUN;
            default:          write_side_next_state = WRITE_SIDE_RESET;   // self-healing
        endcase
    end

    //! Write-side state register
    always_ff @(posedge i_write_clk) begin : write_side_state_register
        write_side_state <= write_side_next_state;
    end

    // ---------------- FSM: read side ----------------
    //! Next-state logic: stay by default; reset has priority, then the transitions
    always_comb begin : read_side_next_state_logic
        read_side_next_state = read_side_state;
        if (read_rst) read_side_next_state = READ_SIDE_RESET;
        else case (read_side_state)
            READ_SIDE_RESET: read_side_next_state = READ_SIDE_RUN;
            READ_SIDE_RUN:   read_side_next_state = READ_SIDE_RUN;
            default:         read_side_next_state = READ_SIDE_RESET;      // self-healing
        endcase
    end

    //! Read-side state register
    always_ff @(posedge i_read_clk) begin : read_side_state_register
        read_side_state <= read_side_next_state;
    end

    // ---------------- State outputs: memory write ----------------
    //! Stores an accepted word at the write pointer
    always_ff @(posedge i_write_clk) begin : memory_write
        if (write_accept) memory[write_ptr_binary[ADDR_WIDTH-1:0]] <= i_write_data;
    end

    // ---------------- State outputs: write pointers ----------------
    //! Write pointer, commit pointer (and its Gray code), read pointer synchroniser; cleared in WRITE_SIDE_RESET
    always_ff @(posedge i_write_clk) begin : write_pointers
        if (write_side_in_reset) begin
            write_ptr_binary          <= '0;
            commit_ptr_binary         <= '0;
            commit_target_ptr         <= '0;
            commit_ptr_gray           <= '0;
            read_ptr_gray_sync_stage1 <= '0;
            read_ptr_gray_sync_stage2 <= '0;
        end else begin
            read_ptr_gray_sync_stage1 <= read_ptr_gray;
            read_ptr_gray_sync_stage2 <= read_ptr_gray_sync_stage1;
            if (write_accept) write_ptr_binary <= write_ptr_binary + 1'b1;
            if (PACKET_MODE) begin
                // the commit pointer chases the last complete frame one step
                // per cycle, so its Gray code only ever changes by one bit
                if (write_accept && i_write_data[LAST_FLAG_BIT]) commit_target_ptr <= write_ptr_binary + 1'b1;
                if (commit_ptr_binary != commit_target_ptr)    commit_ptr_binary <= commit_ptr_binary + 1'b1;
            end else begin
                commit_ptr_binary <= write_ptr_binary + $bits(write_ptr_binary)'(write_accept);
            end
            commit_ptr_gray <= binary_to_gray(commit_ptr_binary);
        end
    end

    // ---------------- State outputs: read pointers ----------------
    //! Read pointer (and its Gray code), commit pointer synchroniser; cleared in READ_SIDE_RESET
    always_ff @(posedge i_read_clk) begin : read_pointers
        if (read_side_in_reset) begin
            read_ptr_binary             <= '0;
            read_ptr_gray               <= '0;
            commit_ptr_gray_sync_stage1 <= '0;
            commit_ptr_gray_sync_stage2 <= '0;
        end else begin
            commit_ptr_gray_sync_stage1 <= commit_ptr_gray;
            commit_ptr_gray_sync_stage2 <= commit_ptr_gray_sync_stage1;
            if (read_load) begin
                read_ptr_binary <= read_ptr_binary + 1'b1;
                read_ptr_gray   <= binary_to_gray(read_ptr_binary + 1'b1);
            end
        end
    end

    // ---------------- Outputs ----------------
    //! Output data register: loads the head word (no reset, data only)
    always_ff @(posedge i_read_clk) begin : read_data_register
        if (read_load) read_data_reg <= memory[read_ptr_binary[ADDR_WIDTH-1:0]];
    end

    //! Output valid register: set on a load, cleared when the word is taken; low in READ_SIDE_RESET
    always_ff @(posedge i_read_clk) begin : read_valid_register
        if (read_side_in_reset) read_valid_reg <= 1'b0;
        else if (read_load)  read_valid_reg <= 1'b1;
        else if (i_read_ready) read_valid_reg <= 1'b0;
    end

    // ---------------- Final assigns ----------------
    assign o_read_valid           = read_valid_reg;
    assign o_read_data            = read_data_reg;
    assign o_write_side_write_ptr = write_ptr_binary;
    // Combinational on purpose: full must reflect the pointers in the same
    // cycle (a registered flag would let one extra write overflow the FIFO).
    // Both inputs are flip-flops, so this is a short path.
    assign o_write_full           = write_side_in_reset | pointers_full;
    // Combinational decode of the synchroniser flops (Gray -> binary); an
    // extra register would only delay the credit return by one cycle.
    assign o_write_side_read_ptr  = synced_read_ptr_binary;
endmodule
