`timescale 1ns/1ps
//! tb_snn_lif_dense_layer - 4-input, 3-output layer: weights from SNNTB/layer_memory_*.hex
//! (weight[0][0] = 256, all else 0), spikes, decay, counts, reset, clear, abort, self-healing.
module tb_snn_lif_dense_layer;
    localparam int INPUT_WIDTH  = 4;   //! inputs
    localparam int OUTPUT_WIDTH = 3;   //! neurons

    logic                       clk = 0;                  //! clock
    logic                       rst = 1;                  //! reset
    logic                       abort = 0;                //! abort strobe
    logic                       timestep_start = 0;       //! start strobe
    logic                       input_valid = 0;          //! input valid
    logic [INPUT_WIDTH-1:0]     input_spikes = '0;        //! input spikes
    logic                       clear_spike_counts = 0;   //! clear counts
    logic                       clear_membranes = 0;      //! clear membranes
    logic                       weight_write_enable = 0;  //! weight write strobe
    logic [31:0]                weight_write_address = 0; //! weight address
    logic signed [15:0]         weight_write_data = 0;    //! weight value
    logic                       layer_busy;               //! busy
    logic                       layer_done;               //! done pulse
    logic [OUTPUT_WIDTH-1:0]    output_spikes;            //! spikes
    logic [OUTPUT_WIDTH*16-1:0] spike_counts;             //! counts
    int                         errors = 0;               //! failed checks

    snn_lif_dense_layer #(
        .INPUT_WIDTH(INPUT_WIDTH), .OUTPUT_WIDTH(OUTPUT_WIDTH), .INPUT_SCALE_Q8(256),
        .WEIGHT_FILE("SNNTB/layer_memory_weight.hex"), .BIAS_FILE("SNNTB/layer_memory_bias.hex")
    ) dut (
        .i_clk(clk), .i_rst(rst), .i_abort(abort),
        .i_timestep_start(timestep_start), .i_input_valid(input_valid), .i_input_spikes(input_spikes),
        .i_clear_spike_counts(clear_spike_counts), .i_clear_membranes(clear_membranes),
        .i_weight_write_enable(weight_write_enable), .i_weight_write_address(weight_write_address),
        .i_weight_write_data(weight_write_data),
        .i_bias_write_enable(1'b0), .i_bias_write_address(32'd0), .i_bias_write_data(16'sd0),
        .o_layer_busy(layer_busy), .o_layer_done_pulse(layer_done), .o_output_spikes(output_spikes),
        .o_spike_counts(spike_counts)
    );

    always #5 clk = ~clk;

    task automatic check(input bit condition, input string message);
        if (!condition) begin $display("ERROR: %s", message); errors++; end
    endtask

    task automatic wait_idle();
        int cycles = 0;
        while (layer_busy && cycles < 200) begin @(posedge clk); cycles++; end
        #1;
    endtask

    task automatic run_timestep(input logic [INPUT_WIDTH-1:0] spikes);
        int cycles = 0;
        wait_idle();
        @(negedge clk); input_spikes = spikes; input_valid = 1; timestep_start = 1;
        @(negedge clk); timestep_start = 0;
        while (!layer_done && cycles < 200) begin @(posedge clk); #1; cycles++; end
        check(layer_done, "timed out waiting for o_layer_done_pulse");
    endtask

    initial begin
        $display("STAGE 1: reset, membrane clear sweep, idle");
        repeat (4) @(negedge clk);
        rst = 0;
        @(negedge clk); clear_spike_counts = 1;
        @(negedge clk); clear_spike_counts = 0;

        $display("STAGE 2: one active input fires neuron 0");
        run_timestep(4'b0001);
        check(output_spikes === 3'b001, $sformatf("timestep 1 spikes expected 001, got %b", output_spikes));
        check(spike_counts === {16'd0, 16'd0, 16'd1}, $sformatf("timestep 1 counts wrong: %h", spike_counts));

        $display("STAGE 3: no input, no spike");
        run_timestep(4'b0000);
        check(output_spikes === 3'b000, $sformatf("timestep 2 spikes expected 000, got %b", output_spikes));

        $display("STAGE 4: cumulative spike counting");
        run_timestep(4'b0001);
        check(output_spikes === 3'b001, $sformatf("timestep 3 spikes expected 001, got %b", output_spikes));
        check(spike_counts[15:0] === 16'd2, $sformatf("count expected 2, got %0d", spike_counts[15:0]));

        $display("STAGE 5: runtime weight write (neuron 2, input 3 = 300) and membrane carry-over");
        @(negedge clk); weight_write_enable = 1; weight_write_address = 2 * INPUT_WIDTH + 3; weight_write_data = 300;
        @(negedge clk); weight_write_enable = 0;
        run_timestep(4'b1000);
        check(output_spikes === 3'b100, $sformatf("weight write: expected 100, got %b", output_spikes));
        // membrane of neuron 2 is now 300 - 256 = 44; one more timestep with no input decays it, no spike
        run_timestep(4'b0000);
        check(dut.u_membrane_ram.memory[2] === 32'sd41, $sformatf("membrane 2 expected 41, got %0d", dut.u_membrane_ram.memory[2]));

        $display("STAGE 6: i_clear_membranes sweeps every membrane to 0");
        wait_idle();
        @(negedge clk); clear_membranes = 1;
        @(negedge clk); clear_membranes = 0;
        wait_idle();
        check(dut.u_membrane_ram.memory[2] === 32'sd0, "i_clear_membranes did not clear membrane 2");

        $display("STAGE 7: start without i_input_valid is ignored");
        input_valid = 0;
        @(negedge clk); timestep_start = 1;
        @(negedge clk); timestep_start = 0;
        repeat (3) @(posedge clk); #1;
        check(layer_busy === 1'b0 && layer_done === 1'b0, "layer started while i_input_valid was low");

        $display("STAGE 8: i_abort mid-timestep returns to idle without done");
        @(negedge clk); input_valid = 1; input_spikes = 4'b0001; timestep_start = 1;
        @(negedge clk); timestep_start = 0;
        repeat (3) @(negedge clk); abort = 1;
        @(negedge clk); abort = 0;
        repeat (2) @(posedge clk); #1;
        check(layer_busy === 1'b0, "busy still set after i_abort");

        $display("STAGE 9: illegal state self-heals through LAYER_RESET");
        force dut.layer_state[2:0] = 3'h7;
        @(posedge clk); #1;
        release dut.layer_state[2:0];
        @(posedge clk); #1;
        check(dut.layer_state == dut.LAYER_RESET || dut.layer_state == dut.LAYER_CLEAR_MEMBRANES,
              "illegal state did not go to LAYER_RESET");
        wait_idle();
        run_timestep(4'b0001);
        check(output_spikes === 3'b001, "layer does not work after self-healing");

        $display("STAGE 10: reset in the middle of a timestep");
        @(negedge clk); input_spikes = 4'b0001; timestep_start = 1;
        @(negedge clk); timestep_start = 0; rst = 1;
        repeat (3) @(negedge clk); rst = 0;
        wait_idle();
        check(spike_counts === '0 && output_spikes === '0, "reset did not clear counts / spikes");

        if (errors == 0) $display("TEST PASSED");
        else             $display("TEST FAILED: %0d errors", errors);
        $finish;
    end
endmodule
