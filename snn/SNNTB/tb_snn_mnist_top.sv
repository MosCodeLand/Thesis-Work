`timescale 1ns/1ps
//! tb_snn_mnist_top - network controller checks on a tiny 4-2-2 network, 2 timesteps.
module tb_snn_mnist_top;
    logic               clk = 0;                   //! clock
    logic               rst = 1;                   //! reset
    logic               inference_start = 0;       //! start strobe
    logic               input_valid = 0;           //! input valid
    logic [3:0]         input_spikes = '0;         //! image
    logic               inference_busy;            //! busy
    logic               inference_done;            //! done pulse
    logic               inference_timeout;         //! watchdog pulse
    logic [0:0]         predicted_class;           //! prediction (2 classes)
    logic [31:0]        class_spike_counts;        //! counts
    logic [1:0]         weight_write_layer = 0;    //! weight write layer
    logic               weight_write_enable = 0;   //! weight write strobe
    logic [31:0]        weight_write_address = 0;  //! weight address
    logic signed [15:0] weight_write_data = 0;     //! weight value
    logic [1:0]         bias_write_layer = 0;      //! bias write layer
    logic               bias_write_enable = 0;     //! bias write strobe
    logic [31:0]        bias_write_address = 0;    //! bias address
    logic signed [15:0] bias_write_data = 0;       //! bias value
    int                 errors = 0;                //! failed checks
    logic               saw_timeout = 0;           //! a timeout pulse was seen

    snn_mnist_top #(
        .INPUT_WIDTH(4), .HIDDEN_WIDTH(2), .OUTPUT_WIDTH(2), .TIMESTEP_COUNT(2), .WATCHDOG_CYCLES(200),
        .LAYER1_WEIGHT_FILE(""), .LAYER1_BIAS_FILE(""), .LAYER2_WEIGHT_FILE(""), .LAYER2_BIAS_FILE("")
    ) dut (
        .i_clk(clk), .i_rst(rst), .i_inference_start(inference_start), .i_input_valid(input_valid),
        .i_input_spikes(input_spikes), .o_inference_busy(inference_busy), .o_inference_done_pulse(inference_done),
        .o_inference_timeout_pulse(inference_timeout), .o_predicted_class(predicted_class),
        .o_class_spike_counts(class_spike_counts),
        .i_weight_write_layer(weight_write_layer), .i_weight_write_enable(weight_write_enable),
        .i_weight_write_address(weight_write_address), .i_weight_write_data(weight_write_data),
        .i_bias_write_layer(bias_write_layer), .i_bias_write_enable(bias_write_enable),
        .i_bias_write_address(bias_write_address), .i_bias_write_data(bias_write_data)
    );

    always #5 clk = ~clk;
    always @(posedge clk) if (inference_timeout) saw_timeout <= 1'b1;

    task automatic check(input bit condition, input string message);
        if (!condition) begin $display("ERROR: %s", message); errors++; end
    endtask

    task automatic write_bias(input logic [1:0] layer, input int address, input logic signed [15:0] value);
        @(negedge clk); bias_write_layer = layer; bias_write_enable = 1; bias_write_address = address; bias_write_data = value;
        @(negedge clk); bias_write_enable = 0;
    endtask

    task automatic run_inference(input logic [3:0] image, input string stage);
        int cycles = 0;
        @(negedge clk); input_spikes = image; input_valid = 1; inference_start = 1;
        @(negedge clk); inference_start = 0; input_valid = 0;
        while (!inference_done && cycles < 2000) begin @(posedge clk); #1; cycles++; end
        check(inference_done, {stage, ": inference did not complete"});
    endtask

    initial begin
        $display("STAGE 1: reset and idle");
        repeat (4) @(negedge clk);
        rst = 0;
        repeat (2) @(posedge clk); #1;
        check(!inference_busy && !inference_done && class_spike_counts === 32'd0, "not idle and clear after reset");

        $display("STAGE 2: start without i_input_valid is ignored");
        @(negedge clk); inference_start = 1;
        repeat (3) @(posedge clk); #1;
        check(!inference_busy, "invalid start set o_inference_busy");
        @(negedge clk); inference_start = 0;

        $display("STAGE 3: all-zero network: no spikes, tie resolves to class 0");
        run_inference(4'b0001, "STAGE 3");
        check(predicted_class === 1'b0 && class_spike_counts === 32'd0, "zero network produced spikes");

        $display("STAGE 4: bias 300 on class 1 fires every timestep");
        write_bias(2'd2, 1, 300);
        run_inference(4'b1111, "STAGE 4");
        check(predicted_class === 1'b1, "class 1 did not win");
        check(class_spike_counts[31:16] === 16'd2, $sformatf("class 1 count expected 2, got %0d", class_spike_counts[31:16]));

        $display("STAGE 5: reset in the middle of an inference");
        @(negedge clk); input_spikes = 4'b1010; input_valid = 1; inference_start = 1;
        @(negedge clk); inference_start = 0; input_valid = 0;
        repeat (10) @(negedge clk); rst = 1;
        repeat (3) @(negedge clk); rst = 0;
        repeat (2) @(posedge clk); #1;
        check(!inference_busy && !inference_done && class_spike_counts === 32'd0, "mid-run reset did not clear");

        $display("STAGE 6: illegal state self-heals through NETWORK_RESET");
        force dut.network_state[3:0] = 4'hF;
        @(posedge clk); #1;
        release dut.network_state[3:0];
        @(posedge clk); #1;
        check(dut.network_state == dut.NETWORK_RESET || dut.network_state == dut.NETWORK_IDLE, "illegal state not healed");

        $display("STAGE 7: layer 2 never finishes -> watchdog timeout, back to idle");
        write_bias(2'd2, 1, 300);
        force dut.u_layer2.o_layer_done_pulse = 1'b0;
        @(negedge clk); input_spikes = 4'b0001; input_valid = 1; inference_start = 1;
        @(negedge clk); inference_start = 0; input_valid = 0;
        repeat (400) @(posedge clk); #1;
        release dut.u_layer2.o_layer_done_pulse;
        check(saw_timeout, "o_inference_timeout_pulse never fired");
        check(!inference_busy, "still busy after the watchdog");

        $display("STAGE 8: back-to-back inferences after recovery");
        run_inference(4'b0001, "STAGE 8 run 1");
        run_inference(4'b0100, "STAGE 8 run 2");
        check(predicted_class === 1'b1 && class_spike_counts[31:16] === 16'd2, "results wrong after recovery");

        if (errors == 0) $display("TEST PASSED");
        else             $display("TEST FAILED: %0d errors", errors);
        $finish;
    end
endmodule
