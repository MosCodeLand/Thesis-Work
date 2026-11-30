`timescale 1ns/1ps
//! tb_snn_neuron_core_mnist - the whole MNIST network on one snn_neuron_core, checked bit-exact
//! against the Python golden model (SNNPY/make_core_vectors.py, pipelined semantics).
//!
//! Vectors (run from snn/): SNNTB/mnist_vectors/ (python SNNPY/make_core_vectors.py --partition single)
//! The testbench plays the fabric:
//!   - loads core_load_node0.hex through the weight write port (PKT_WR words),
//!   - per image: clear (CORE_REG_CONTROL), one persistent PKT_SPIKE frame with the image,
//!     then TIMESTEPS ticks; the next tick only after o_core_tick_done and after every
//!     looped-back spike was accepted (the barrier guarantee),
//!   - loops PKT_SPIKE frames from core_out back into core_in (the router's broadcast
//!     includes the sender), counts PKT_OUT spikes per class,
//!   - random back-pressure on core_out and random gaps on core_in.
//! Plusargs: +IMAGES=<n> (default 20, at most the number of vectors).
module tb_snn_neuron_core_mnist import snn_pkg::*;;
    localparam int    TIMESTEPS     = 25;                            //! timesteps per image
    localparam int    MAX_IMAGES    = 1000;                          //! vector capacity
    localparam int    OUTPUT_FIRST  = 912;                           //! global ID of class 0
    localparam string VECTORS       = "SNNTB/mnist_vectors/";        //! vector directory (cwd = snn/)

    logic        clk = 0;                                            //! clock
    logic        rst = 1;                                            //! reset
    logic [63:0] core_in_tdata = '0;                                 //! core_in data
    logic        core_in_tlast = 0;                                  //! core_in last
    logic        core_in_tvalid = 0;                                 //! core_in valid
    logic        core_in_tready;                                     //! core_in ready
    logic [63:0] core_out_tdata;                                     //! core_out data
    logic        core_out_tlast;                                     //! core_out last
    logic        core_out_tvalid;                                    //! core_out valid
    logic        core_out_tready = 0;                                //! core_out ready
    logic        tick = 0;                                           //! tick pulse
    logic [31:0] tick_timestep = '0;                                 //! tick timestep
    logic        tick_done;                                          //! tick done pulse
    logic        write_valid = 0;                                    //! weight write valid
    logic [63:0] write_addr = '0;                                    //! weight write address
    logic [63:0] write_data = '0;                                    //! weight write data
    logic        write_ready;                                        //! weight write ready
    logic        memory_idle;                                        //! weight memory idle

    logic [127:0] load_words [40000];                                //! {address, data} PKT_WR image
    logic [31:0]  input_words [MAX_IMAGES * 800];                    //! per image: count, pixel IDs
    logic [15:0]  golden_counts [MAX_IMAGES * 10];                   //! expected class counts
    logic [3:0]   labels [MAX_IMAGES];                               //! true labels
    logic [64:0]  loopback [$];                                      //! {last, data} beats waiting for core_in
    int           class_counts [10];                                 //! PKT_OUT spikes per class, this image
    int           errors = 0;                                        //! mismatches
    int           correct = 0;                                       //! predictions equal to the label
    int           images = 20;                                       //! images to run
    int           seed = 7;                                          //! random seed
    int           out_frame_beats_left = 0;                          //! payload beats left in the current core_out frame
    logic         out_frame_is_output = 0;                           //! current core_out frame is PKT_OUT
    logic         out_frame_is_spike = 0;                            //! current core_out frame is PKT_SPIKE
    logic         done_seen = 0;                                     //! o_core_tick_done seen for the current tick

    snn_neuron_core #(.MAX_NEURONS(256), .WEIGHT_DEPTH(131072), .SEND_WATCHDOG_CYCLES(100000)) dut (
        .i_clk(clk), .i_rst(rst), .i_node_id(8'd0),
        .i_core_in_tdata(core_in_tdata), .i_core_in_tlast(core_in_tlast), .i_core_in_tuser(1'b0),
        .i_core_in_tvalid(core_in_tvalid), .o_core_in_tready(core_in_tready),
        .o_core_out_tdata(core_out_tdata), .o_core_out_tlast(core_out_tlast),
        .o_core_out_tvalid(core_out_tvalid), .i_core_out_tready(core_out_tready),
        .i_core_tick_pulse(tick), .i_core_tick_timestep(tick_timestep), .o_core_tick_done(tick_done),
        .o_core_timestep(),
        .i_weight_write_valid(write_valid), .i_weight_write_addr(write_addr), .i_weight_write_data(write_data),
        .o_weight_write_ready(write_ready), .o_weight_memory_idle(memory_idle),
        .o_dropped_frame_count(), .o_send_watchdog_pulse(), .o_config_error()
    );

    always #5 clk = ~clk;

    // ---------------- core_out: count outputs, loop spike frames back ----------------
    snn_hdr_t header;                                                //! header of the current core_out frame

    always @(posedge clk) begin : core_out_monitor
        if (tick_done) done_seen <= 1'b1;
        if (core_out_tvalid && core_out_tready) begin
            if (out_frame_beats_left == 0) begin                       // header
                header = core_out_tdata;
                out_frame_is_spike  = (header.ptype == PKT_SPIKE);
                out_frame_is_output = (header.ptype == PKT_OUT);
                if (!out_frame_is_spike && !out_frame_is_output) begin
                    $display("ERROR: core sent frame type %0h", header.ptype); errors++;
                end
                if (header.arg != tick_timestep) begin
                    $display("ERROR: frame for timestep %0d during timestep %0d", header.arg, tick_timestep); errors++;
                end
                out_frame_beats_left = header.len;
            end else begin
                out_frame_beats_left--;
                if (out_frame_is_output)
                    for (int entry = 0; entry < 2; entry++)
                        if (core_out_tdata[32*entry + 31]) begin
                            if (core_out_tdata[32*entry +: 31] >= OUTPUT_FIRST && core_out_tdata[32*entry +: 31] < OUTPUT_FIRST + 10)
                                class_counts[core_out_tdata[32*entry +: 31] - OUTPUT_FIRST]++;
                            else begin $display("ERROR: PKT_OUT spike from neuron %0d", core_out_tdata[32*entry +: 31]); errors++; end
                        end
            end
            if (core_out_tlast != (out_frame_beats_left == 0)) begin
                $display("ERROR: core_out tlast does not match the header length"); errors++;
            end
            if (out_frame_is_spike) loopback.push_back({core_out_tlast, core_out_tdata});
        end
        core_out_tready <= ({$random(seed)} % 4) != 0;
    end

    // ---------------- core_in driver: presents the loopback queue head, pops it on the handshake ----------------
    always @(posedge clk) begin : core_in_driver
        if (core_in_tvalid && core_in_tready) begin
            void'(loopback.pop_front());
            core_in_tvalid <= 1'b0;
        end else if (!core_in_tvalid && loopback.size() != 0 && ({$random(seed)} % 3) != 0) begin
            {core_in_tlast, core_in_tdata} <= loopback[0];
            core_in_tvalid <= 1'b1;
        end
    end

    task automatic write_word(input logic [63:0] address, input logic [63:0] data);
        @(negedge clk); write_valid = 1; write_addr = address; write_data = data;
        @(posedge clk); while (!write_ready) @(posedge clk);
        @(negedge clk); write_valid = 0;
    endtask

    task automatic send_image(input int image, inout int word);
        int count, sent, frame;
        logic [31:0] entry [2];
        count = input_words[word]; word++;
        sent = 0;
        while (sent < count) begin
            frame = (count - sent > 510) ? 510 : count - sent;
            loopback.push_back({1'b0, mk_hdr(PKT_SPIKE, 8'hFF, 8'd0, 8'((frame + 1) / 2), 32'd0) | (64'd1 << (56 + FLAG_PERSISTENT))});
            for (int beat = 0; beat < (frame + 1) / 2; beat++) begin
                for (int e = 0; e < 2; e++) begin
                    if (2 * beat + e < frame) entry[e] = {1'b1, input_words[word + sent + 2 * beat + e][30:0]};
                    else                      entry[e] = 32'd0;
                end
                loopback.push_back({beat == (frame + 1) / 2 - 1, entry[1], entry[0]});
            end
            sent += frame;
        end
        word += count;
    endtask

    initial begin : stimulus
        int word, cycles, prediction;
        if ($value$plusargs("IMAGES=%d", images)) ;
        $readmemh({VECTORS, "core_load_node0.hex"}, load_words);
        $readmemh({VECTORS, "input_spikes.hex"}, input_words);
        $readmemh({VECTORS, "golden_pipelined.hex"}, golden_counts);
        $readmemh({VECTORS, "labels.hex"}, labels);

        repeat (5) @(negedge clk);
        rst = 0;
        wait (memory_idle);

        // ---- load the network (PKT_WR image) ----
        for (int i = 0; load_words[i] !== {128{1'b1}}; i++) write_word(load_words[i][127:64], load_words[i][63:0]);
        $display("%t: network loaded", $time);

        word = 0;
        for (int image = 0; image < images; image++) begin
            // clear the core state once the last timestep's spikes have reached the core, wait until done
            while (loopback.size() != 0) @(posedge clk);
            write_word(core_address(CORE_REGION_REGISTERS, CORE_REG_CONTROL), 64'd1);
            @(posedge clk); while (!memory_idle) @(posedge clk);
            send_image(image, word);
            for (int c = 0; c < 10; c++) class_counts[c] = 0;
            for (int t = 0; t < TIMESTEPS; t++) begin
                // barrier: every looped-back spike accepted by the core before the next tick
                while (loopback.size() != 0) @(posedge clk);
                @(negedge clk); tick = 1; tick_timestep = t; done_seen = 0;
                @(negedge clk); tick = 0;
                cycles = 0;
                while (!done_seen && cycles < 1000000) begin @(posedge clk); cycles++; end
                if (!done_seen) begin $display("ERROR: image %0d timestep %0d: no o_core_tick_done", image, t); errors++; end
            end
            prediction = 0;
            for (int c = 0; c < 10; c++) begin
                if (class_counts[c] != golden_counts[10 * image + c]) begin
                    $display("ERROR: image %0d class %0d: RTL %0d spikes, golden %0d", image, c, class_counts[c],
                             golden_counts[10 * image + c]);
                    errors++;
                end
                if (class_counts[c] > class_counts[prediction]) prediction = c;
            end
            if (prediction == labels[image]) correct++;
            $display("image %0d: label %0d predicted %0d counts %0d %0d %0d %0d %0d %0d %0d %0d %0d %0d", image,
                     labels[image], prediction, class_counts[0], class_counts[1], class_counts[2], class_counts[3],
                     class_counts[4], class_counts[5], class_counts[6], class_counts[7], class_counts[8], class_counts[9]);
        end
        $display("%0d/%0d predictions correct, %0d mismatches against the golden model", correct, images, errors);
        if (errors == 0) $display("TEST PASSED");
        else             $display("TEST FAILED: %0d errors", errors);
        $finish;
    end
endmodule
