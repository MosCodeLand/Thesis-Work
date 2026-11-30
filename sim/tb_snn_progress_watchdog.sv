// ---------------------------------------------------------------------------
// tb_snn_progress_watchdog
// Checks: fires exactly after limit_cycles armed cycles without progress;
// fires again every limit_cycles cycles while still stuck; progress or
// dropping 'arm' restarts the count; limit_cycles = 0 disables it.
// ---------------------------------------------------------------------------
`timescale 1ns/1ps
module tb_snn_progress_watchdog;
    logic clk = 0, rst = 1;
    always #5 clk = ~clk;

    logic [15:0] limit_cycles = 16'd10;                //! watchdog limit under test
    logic        arm = 0, progress = 0, expired_pulse;

    snn_progress_watchdog #(.COUNT_WIDTH(16)) dut (
        .i_clk(clk), .i_rst(rst), .i_limit_cycles(limit_cycles), .i_arm(arm),
        .i_progress(progress), .o_expired_pulse(expired_pulse));

    // cycle counter and log of the cycles at which the watchdog fired
    int cycle = 0, expiry_count = 0;
    int expiry_cycle [8];
    always @(posedge clk) begin
        cycle++;
        if (expired_pulse) begin
            if (expiry_count < 8) expiry_cycle[expiry_count] = cycle;
            expiry_count++;
        end
    end

    int fails = 0;
    task automatic check(input bit condition, input string message);
        if (!condition) begin fails++; $display("FAIL %s", message); end
        else $display("ok   %s", message);
    endtask

    int arm_cycle;
    initial begin
        repeat (3) @(posedge clk);
        #1 rst = 0;

        // armed and stuck: fires after 10 cycles, then every 10
        @(posedge clk); #1 arm = 1; arm_cycle = cycle;
        repeat (35) @(posedge clk);
        #1 arm = 0;
        check(expiry_count == 3, $sformatf("stuck for 35 cycles with limit 10 -> 3 expiries (got %0d)", expiry_count));
        check(expiry_cycle[1] - expiry_cycle[0] == 10 && expiry_cycle[2] - expiry_cycle[1] == 10,
              "re-fires every limit_cycles cycles");
        check(expiry_cycle[0] - arm_cycle >= 10 && expiry_cycle[0] - arm_cycle <= 12, "first expiry after ~limit cycles");

        // progress every 5 cycles: never fires
        expiry_count = 0;
        @(posedge clk); #1 arm = 1;
        for (int i = 0; i < 10; i++) begin
            repeat (5) @(posedge clk);
            #1 progress = 1; @(posedge clk); #1 progress = 0;
        end
        #1 arm = 0;
        check(expiry_count == 0, "regular progress keeps it quiet");

        // arm toggling restarts the count
        expiry_count = 0;
        for (int i = 0; i < 6; i++) begin
            @(posedge clk); #1 arm = 1; repeat (7) @(posedge clk); #1 arm = 0;
        end
        check(expiry_count == 0, "dropping 'arm' (not waiting any more) restarts the count");

        // disabled
        expiry_count = 0; limit_cycles = 16'd0;
        @(posedge clk); #1 arm = 1; repeat (100) @(posedge clk); #1 arm = 0;
        check(expiry_count == 0, "limit_cycles = 0 disables the watchdog");

        if (fails == 0) $display("TEST PASSED: tb_snn_progress_watchdog");
        else            $display("TEST FAILED: tb_snn_progress_watchdog (%0d failures)", fails);
        $finish;
    end
endmodule
