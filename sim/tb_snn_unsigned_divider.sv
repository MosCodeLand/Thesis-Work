// ---------------------------------------------------------------------------
// tb_snn_unsigned_divider - serial divider vs. the simulator's own '/' operator
// Corner cases (0/x, x/0, x/1, dividend<divisor, all ones) then 3000 random
// pairs. Fault: the bit counter is corrupted mid-divide (upset); the FSM must
// still finish promptly and the next divide must be correct.
// ---------------------------------------------------------------------------
`timescale 1ns/1ps
module tb_snn_unsigned_divider;
    localparam int WIDTH = 48;                      //! divider width under test
    logic clk = 0, rst = 1;
    always #5 clk = ~clk;

    logic             start = 0, busy, done_pulse;
    logic [WIDTH-1:0] dividend = 0, divisor = 0, quotient;

    snn_unsigned_divider #(.DATA_WIDTH(WIDTH)) dut (
        .i_clk(clk), .i_rst(rst), .i_start(start), .i_dividend(dividend), .i_divisor(divisor),
        .o_busy(busy), .o_done_pulse(done_pulse), .o_quotient(quotient));

    int fails = 0, division_count = 0;
    integer seed = 77;

    //! Runs one divide and compares against the reference (x/0 saturates to all ones)
    task automatic divide_and_check(input logic [WIDTH-1:0] test_dividend, input logic [WIDTH-1:0] test_divisor);
        logic [WIDTH-1:0] expected_quotient;
        expected_quotient = (test_divisor == 0) ? '1 : test_dividend / test_divisor;
        @(posedge clk); #1;
        dividend = test_dividend; divisor = test_divisor; start = 1;
        @(posedge clk); #1 start = 0;
        while (!done_pulse) @(posedge clk);
        #1;
        division_count++;
        if (quotient !== expected_quotient) begin
            fails++;
            if (fails < 10) $display("FAIL %0d / %0d = %0d, expected %0d", test_dividend, test_divisor, quotient, expected_quotient);
        end
    endtask

    logic [WIDTH-1:0] random_dividend, random_divisor;
    initial begin
        repeat (3) @(posedge clk);
        #1 rst = 0;
        divide_and_check(0, 5);
        divide_and_check(5, 0);
        divide_and_check(123456789, 1);
        divide_and_check(3, 7);
        divide_and_check('1, 1);
        divide_and_check('1, '1);
        divide_and_check(48'd73400320, 48'd1000);        // allocator-style numbers
        divide_and_check(48'd100, 48'd100);
        for (int k = 0; k < 3000; k++) begin
            random_dividend = {$random(seed), $random(seed)};
            case (k % 3)
                0: random_divisor = {$random(seed), $random(seed)};
                1: random_divisor = 48'($random(seed)) & 48'hFFFF;          // small divisors
                2: random_divisor = random_dividend >> ({$random(seed)} % 40); // near the dividend
            endcase
            divide_and_check(random_dividend, random_divisor);
        end
        // ---- upset: bit counter corrupted to an out-of-range value mid-divide ----
        @(posedge clk); #1; dividend = 48'd1000; divisor = 48'd7; start = 1;
        @(posedge clk); #1 start = 0;
        repeat (5) @(posedge clk);
        @(negedge clk) dut.bit_count = 6'd63;
        repeat (3) @(posedge clk);
        // divider_state encoding: 0 = DIVIDER_RESET, 1 = DIVIDER_IDLE, 2 = DIVIDER_RUN
        if (dut.divider_state != 1) begin fails++; $display("FAIL divider stuck after counter upset"); end
        else $display("ok   corrupted counter: divider returned to idle");
        if (busy) begin fails++; $display("FAIL busy still set after counter upset"); end
        divide_and_check(48'd1000, 48'd7);
        if (quotient != 48'd142) begin fails++; $display("FAIL divide after upset"); end
        else $display("ok   next divide after the upset is correct");

        if (fails == 0) $display("TEST PASSED: tb_snn_unsigned_divider (%0d divisions)", division_count);
        else            $display("TEST FAILED: tb_snn_unsigned_divider (%0d of %0d wrong)", fails, division_count);
        $finish;
    end
endmodule
