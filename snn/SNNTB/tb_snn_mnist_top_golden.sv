`timescale 1ns/1ps
//! tb_snn_mnist_top_golden - snn_mnist_top with the trained weights, class counts checked bit-exact
//! against the Python model (SNNPY/make_core_vectors.py, golden_same_timestep.hex).
//! Run from snn/. Plusargs: +IMAGES=<n> (default 1; the serial reference engine needs ~2.5M clocks per image).
module tb_snn_mnist_top_golden;
    localparam string VECTORS    = "SNNTB/mnist_vectors/";     //! vector directory (cwd = snn/)
    localparam int    MAX_IMAGES = 1000;                       //! vector capacity

    logic         clk = 0;                                     //! clock
    logic         rst = 1;                                     //! reset
    logic         start = 0;                                   //! inference start
    logic [783:0] image = '0;                                  //! binary image
    logic         busy;                                        //! busy
    logic         done;                                        //! done pulse
    logic         timeout;                                     //! watchdog pulse
    logic [3:0]   predicted;                                   //! prediction
    logic [159:0] counts;                                      //! class counts
    logic [31:0]  input_words [MAX_IMAGES * 800];              //! per image: count, pixel IDs
    logic [15:0]  golden_counts [MAX_IMAGES * 10];             //! expected class counts
    logic [3:0]   labels [MAX_IMAGES];                         //! true labels
    int           errors = 0;                                  //! mismatches
    int           images = 1;                                  //! images to run

    snn_mnist_top dut (
        .i_clk(clk), .i_rst(rst), .i_inference_start(start), .i_input_valid(1'b1), .i_input_spikes(image),
        .o_inference_busy(busy), .o_inference_done_pulse(done), .o_inference_timeout_pulse(timeout),
        .o_predicted_class(predicted), .o_class_spike_counts(counts),
        .i_weight_write_layer(2'd0), .i_weight_write_enable(1'b0), .i_weight_write_address(32'd0),
        .i_weight_write_data(16'sd0), .i_bias_write_layer(2'd0), .i_bias_write_enable(1'b0),
        .i_bias_write_address(32'd0), .i_bias_write_data(16'sd0)
    );

    always #5 clk = ~clk;

    initial begin : stimulus
        int word, count;
        if ($value$plusargs("IMAGES=%d", images)) ;
        $readmemh({VECTORS, "input_spikes.hex"}, input_words);
        $readmemh({VECTORS, "golden_same_timestep.hex"}, golden_counts);
        $readmemh({VECTORS, "labels.hex"}, labels);
        repeat (5) @(negedge clk);
        rst = 0;
        word = 0;
        for (int i = 0; i < images; i++) begin
            image = '0;
            count = input_words[word]; word++;
            for (int k = 0; k < count; k++) image[input_words[word + k]] = 1'b1;
            word += count;
            wait (!busy);
            @(negedge clk); start = 1;
            @(negedge clk); start = 0;
            @(posedge done or posedge timeout);
            #1;
            if (timeout) begin $display("ERROR: image %0d timed out", i); errors++; end
            for (int c = 0; c < 10; c++)
                if (counts[16*c +: 16] != golden_counts[10 * i + c]) begin
                    $display("ERROR: image %0d class %0d: RTL %0d, golden %0d", i, c, counts[16*c +: 16], golden_counts[10 * i + c]);
                    errors++;
                end
            $display("image %0d: label %0d predicted %0d", i, labels[i], predicted);
        end
        if (errors == 0) $display("TEST PASSED");
        else             $display("TEST FAILED: %0d errors", errors);
        $finish;
    end
endmodule
