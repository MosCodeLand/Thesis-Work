`timescale 1ns/1ps
//! tb_snn_lif_dense_fixed_scale - the weight sum is scaled ONCE, then the bias is added.
//! Two active inputs of weight 16 with scale 13/256: per-weight rounding would give
//! 0 + 0 + 255 < 256 (no spike); scaling the sum gives (32*13)>>8 = 1, + 255 = 256 (spike).
module tb_snn_lif_dense_fixed_scale;
    localparam int INPUT_WIDTH  = 2;   //! inputs
    localparam int OUTPUT_WIDTH = 1;   //! neurons

    logic                    clk = 0;                  //! clock
    logic                    rst = 1;                  //! reset
    logic                    timestep_start = 0;       //! start strobe
    logic                    input_valid = 0;          //! input valid
    logic [INPUT_WIDTH-1:0]  input_spikes = '0;        //! input spikes
    logic                    weight_write_enable = 0;  //! weight write strobe
    logic [31:0]             weight_write_address = 0; //! weight address
    logic signed [15:0]      weight_write_data = 0;    //! weight value
    logic                    bias_write_enable = 0;    //! bias write strobe
    logic signed [15:0]      bias_write_data = 0;      //! bias value
    logic                    layer_busy;               //! busy
    logic                    layer_done;               //! done pulse
    logic [OUTPUT_WIDTH-1:0] output_spikes;            //! spikes
    int                      errors = 0;               //! failed checks

    snn_lif_dense_layer #(.INPUT_WIDTH(INPUT_WIDTH), .OUTPUT_WIDTH(OUTPUT_WIDTH), .INPUT_SCALE_Q8(13)) dut (
        .i_clk(clk), .i_rst(rst), .i_abort(1'b0),
        .i_timestep_start(timestep_start), .i_input_valid(input_valid), .i_input_spikes(input_spikes),
        .i_clear_spike_counts(1'b0), .i_clear_membranes(1'b0),
        .i_weight_write_enable(weight_write_enable), .i_weight_write_address(weight_write_address),
        .i_weight_write_data(weight_write_data),
        .i_bias_write_enable(bias_write_enable), .i_bias_write_address(32'd0), .i_bias_write_data(bias_write_data),
        .o_layer_busy(layer_busy), .o_layer_done_pulse(layer_done), .o_output_spikes(output_spikes), .o_spike_counts()
    );

    always #5 clk = ~clk;

    initial begin
        repeat (4) @(negedge clk);
        rst = 0;
        @(negedge clk); weight_write_enable = 1; weight_write_address = 0; weight_write_data = 16;
        @(negedge clk); weight_write_address = 1;
        @(negedge clk); weight_write_enable = 0; bias_write_enable = 1; bias_write_data = 255;
        @(negedge clk); bias_write_enable = 0;
        wait (!layer_busy);
        @(negedge clk); input_spikes = 2'b11; input_valid = 1; timestep_start = 1;
        @(negedge clk); timestep_start = 0;
        fork : wait_done
            begin wait (layer_done); disable wait_done; end
            begin repeat (100) @(posedge clk); $display("ERROR: timed out"); errors++; disable wait_done; end
        join
        #1;
        if (output_spikes !== 1'b1) begin
            $display("ERROR: the weight sum must be scaled once before the bias and threshold");
            errors++;
        end
        if (errors == 0) $display("TEST PASSED");
        else             $display("TEST FAILED: %0d errors", errors);
        $finish;
    end
endmodule
