// ---------------------------------------------------------------------------
// tb_snn_dual_clock_fifo
// Four independent harnesses with different clock ratios / modes / depths.
// Each checks: in-order data, no loss/duplication (so no overflow/underflow),
// correct 'last' flags, and in PACKET_MODE that no beat of a frame is visible
// before the writer has finished writing that frame.
// ---------------------------------------------------------------------------
`timescale 1ns/1ps

//! One FIFO instance with a random writer and a random reader/scoreboard.
//! Data word = {last flag, 32-bit sequence number}.
module dual_clock_fifo_harness #(
    parameter real WRITE_PERIOD      = 4.0,    //! write clock period (ns)
    parameter real READ_PERIOD       = 7.0,    //! read clock period (ns)
    parameter bit  PACKET_MODE       = 1'b0,   //! FIFO packet mode
    parameter int  ADDR_WIDTH        = 4,      //! FIFO depth = 2**ADDR_WIDTH
    parameter int  BEAT_COUNT        = 4000,   //! beats to send
    parameter int  WRITE_PROBABILITY = 3,      //! write attempt probability WRITE_PROBABILITY/4
    parameter int  READ_PROBABILITY  = 3,      //! read ready probability READ_PROBABILITY/4
    parameter int  SEED              = 1       //! random seed
)(
    output logic o_finished,                     //! all beats received
    output int   o_errors                        //! scoreboard error count
);
    localparam int MAX_FRAME_BEATS = 1 << ADDR_WIDTH;   //! longest frame (packet mode limit)

    logic write_clk = 0, read_clk = 0, rst = 1;
    always #(WRITE_PERIOD/2.0) write_clk = ~write_clk;
    always #(READ_PERIOD/2.0)  read_clk  = ~read_clk;

    logic        write_enable, write_full, read_valid, read_ready;
    logic [32:0] write_data, read_data;

    snn_dual_clock_fifo #(.DATA_WIDTH(33), .ADDR_WIDTH(ADDR_WIDTH), .PACKET_MODE(PACKET_MODE),
                          .LAST_FLAG_BIT(32)) dut (
        .i_rst(rst),
        .i_write_clk(write_clk), .i_write_enable(write_enable), .i_write_data(write_data),
        .o_write_full(write_full), .o_write_side_read_ptr(), .o_write_side_write_ptr(),
        .i_read_clk(read_clk), .o_read_valid(read_valid), .o_read_data(read_data), .i_read_ready(read_ready)
    );

    // ---------------- writer ----------------
    integer write_seed, read_seed;
    int     write_sequence;          // beats accepted so far
    int     frame_position;          // beat index inside the current frame
    int     frame_length;            // length of the current frame
    int     frames_written;          // frames completely written
    int     next_sequence, next_position, length;
    logic   last_flag_of [BEAT_COUNT];   // expected last flag per sequence number

    initial begin write_seed = SEED; read_seed = SEED * 7 + 3; end

    always @(posedge write_clk) begin
        if (rst) begin
            write_enable <= 1'b0; write_data <= '0; write_sequence <= 0; frame_position <= 0;
            frame_length <= 1; frames_written <= 0;
        end else begin
            next_sequence = write_sequence; next_position = frame_position;
            if (write_enable && !write_full) begin
                next_sequence = next_sequence + 1;
                if (write_data[32]) begin frames_written <= frames_written + 1; next_position = 0; end
                else next_position = next_position + 1;
            end
            write_sequence <= next_sequence; frame_position <= next_position;
            if (!write_enable || !write_full) begin
                if (next_sequence < BEAT_COUNT && ({$random(write_seed)} % 4) < WRITE_PROBABILITY) begin
                    if (next_position == 0) begin
                        length = 1 + {$random(write_seed)} % MAX_FRAME_BEATS; frame_length <= length;
                    end else length = frame_length;
                    write_enable <= 1'b1;
                    write_data   <= {((next_position + 1 == length) || (next_sequence == BEAT_COUNT - 1)),
                                     32'(next_sequence)};
                    last_flag_of[next_sequence] = ((next_position + 1 == length) || (next_sequence == BEAT_COUNT - 1));
                end else begin
                    write_enable <= 1'b0;
                end
            end
        end
    end

    // ---------------- reader / scoreboard ----------------
    int expected_sequence, frames_read;
    always @(posedge read_clk) begin
        if (rst) begin
            read_ready <= 1'b0; expected_sequence <= 0; frames_read <= 0;
        end else begin
            read_ready <= ({$random(read_seed)} % 4) < READ_PROBABILITY;
            if (read_valid && read_ready) begin
                if (read_data[31:0] !== 32'(expected_sequence)) begin
                    o_errors = o_errors + 1;
                    if (o_errors < 10) $display("%t %m ERROR data %0d expected %0d", $time, read_data[31:0], expected_sequence);
                end
                if (read_data[32] !== last_flag_of[expected_sequence]) begin
                    o_errors = o_errors + 1;
                    if (o_errors < 10) $display("%t %m ERROR last flag wrong at %0d", $time, expected_sequence);
                end
                if (PACKET_MODE && frames_read >= frames_written) begin
                    o_errors = o_errors + 1;
                    if (o_errors < 10) $display("%t %m ERROR frame %0d visible before fully written", $time, frames_read);
                end
                expected_sequence <= expected_sequence + 1;
                if (read_data[32]) frames_read <= frames_read + 1;
                if (expected_sequence + 1 == BEAT_COUNT) o_finished <= 1'b1;
            end
        end
    end

    initial begin
        o_finished = 1'b0;
        o_errors   = 0;
        #100 rst = 0;
    end
endmodule

module tb_snn_dual_clock_fifo;
    logic finished0, finished1, finished2, finished3;
    int   errors0, errors1, errors2, errors3;

    // write fast / read slow, streaming mode, tiny FIFO -> constantly full
    dual_clock_fifo_harness #(.WRITE_PERIOD(4.0), .READ_PERIOD(7.0), .PACKET_MODE(1'b0), .ADDR_WIDTH(4),
                              .SEED(11)) u_harness0 (.o_finished(finished0), .o_errors(errors0));
    // write slow / read fast, packet mode -> constantly empty, frames gated
    dual_clock_fifo_harness #(.WRITE_PERIOD(7.0), .READ_PERIOD(3.0), .PACKET_MODE(1'b1), .ADDR_WIDTH(4),
                              .SEED(22)) u_harness1 (.o_finished(finished1), .o_errors(errors1));
    // near-equal clocks, packet mode, bigger FIFO, heavy read backpressure
    dual_clock_fifo_harness #(.WRITE_PERIOD(5.0), .READ_PERIOD(5.3), .PACKET_MODE(1'b1), .ADDR_WIDTH(6),
                              .READ_PROBABILITY(1), .SEED(33)) u_harness2 (.o_finished(finished2), .o_errors(errors2));
    // streaming mode, read side mostly stalled
    dual_clock_fifo_harness #(.WRITE_PERIOD(3.3), .READ_PERIOD(3.1), .PACKET_MODE(1'b0), .ADDR_WIDTH(3),
                              .READ_PROBABILITY(1), .SEED(44)) u_harness3 (.o_finished(finished3), .o_errors(errors3));

    initial begin
        fork
            wait (finished0 && finished1 && finished2 && finished3);
            #2_000_000;
        join_any
        if (finished0 && finished1 && finished2 && finished3 && (errors0 + errors1 + errors2 + errors3) == 0)
            $display("TEST PASSED: tb_snn_dual_clock_fifo (4 configurations x 4000 beats)");
        else
            $display("TEST FAILED: tb_snn_dual_clock_fifo finished=%b%b%b%b errors=%0d/%0d/%0d/%0d",
                     finished0, finished1, finished2, finished3, errors0, errors1, errors2, errors3);
        $finish;
    end
endmodule
