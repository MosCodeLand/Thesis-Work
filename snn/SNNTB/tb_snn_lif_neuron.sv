`timescale 1ns/1ps
//! tb_snn_lif_neuron - directed checks of the one-neuron LIF arithmetic.
module tb_snn_lif_neuron;
    logic signed [31:0] membrane;          //! membrane before the update
    logic signed [31:0] weighted_input;    //! input current
    logic signed [31:0] updated_membrane;  //! membrane after the update
    logic               spike;             //! fired
    int                 errors = 0;        //! failed checks

    snn_lif_neuron #(.ACCUMULATOR_WIDTH(32)) dut (
        .i_membrane       (membrane),
        .i_weighted_input (weighted_input),
        .i_beta_q15       (16'd31130),
        .i_threshold      (32'sd256),
        .o_membrane       (updated_membrane),
        .o_spike          (spike)
    );

    task automatic check_case(input logic signed [31:0] old_value, input logic signed [31:0] input_value,
                              input logic expected_spike, input logic signed [31:0] expected_membrane,
                              input string stage_name);
        membrane       = old_value;
        weighted_input = input_value;
        #1;
        if (spike !== expected_spike || updated_membrane !== expected_membrane) begin
            $display("ERROR: %s expected spike=%b membrane=%0d, got spike=%b membrane=%0d",
                     stage_name, expected_spike, expected_membrane, spike, updated_membrane);
            errors++;
        end
    endtask

    initial begin
        $display("STAGE 1: threshold boundary and zero input");   check_case(0, 256, 1'b1, 0, "threshold boundary");
        $display("STAGE 2: existing threshold membrane");         check_case(270, 0, 1'b1, 0, "threshold membrane");
        $display("STAGE 3: decay below threshold");               check_case(128, 0, 1'b0, 121, "sub-threshold decay");
        $display("STAGE 4: negative weighted input");             check_case(128, -16, 1'b0, 105, "negative accumulation");
        $display("STAGE 5: large accumulation threshold crossing"); check_case(200, 1000, 1'b1, 934, "large threshold crossing");
        $display("STAGE 6: negative membrane decays toward zero"); check_case(-100, 0, 1'b0, -96, "negative decay (>>> floors: -95.001 -> -96)");
        if (errors == 0) $display("TEST PASSED");
        else             $display("TEST FAILED: %0d errors", errors);
        $finish;
    end
endmodule
