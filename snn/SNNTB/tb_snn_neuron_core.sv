`timescale 1ns/1ps
//! tb_snn_neuron_core - directed checks of snn_neuron_core against a small reference model.
//!
//! Network A (4 local neurons, global IDs 1000..1003):
//!   P0: sources 100..103 -> neuron 0, 1 target  (consecutive spikes hit the same accumulator:
//!                                               exercises read-after-write forwarding)
//!   P1: sources 100..101 -> neurons 1..3, 3 targets
//!   neuron 2 has input scale 0.5, neuron 3 is an output neuron (PKT_OUT)
//! Stages: forwarding, aborted frame, non-spike frame, persistent input, clear, tick during a
//! clear, frame splitting (600 firing neurons: 510 + 80 spikes, then 10 outputs), back-pressure,
//! illegal-state self-healing. Every timestep the emitted spikes and the membranes are compared
//! with the model.
module tb_snn_neuron_core import snn_pkg::*;;
    localparam int FIRST_ID = 1000;                              //! global ID of local neuron 0

    logic        clk = 0;                                        //! clock
    logic        rst = 1;                                        //! reset
    logic [63:0] in_data = '0;                                   //! core_in data
    logic        in_last = 0;                                    //! core_in last
    logic        in_user = 0;                                    //! core_in user (abort)
    logic        in_valid = 0;                                   //! core_in valid
    logic        in_ready;                                       //! core_in ready
    logic [63:0] out_data;                                       //! core_out data
    logic        out_last;                                       //! core_out last
    logic        out_valid;                                      //! core_out valid
    logic        out_ready = 0;                                  //! core_out ready
    logic        tick = 0;                                       //! tick pulse
    logic [31:0] tick_timestep = '0;                             //! tick timestep
    logic        tick_done;                                      //! tick done
    logic        write_valid = 0;                                //! weight write valid
    logic [63:0] write_addr = '0;                                //! weight write address
    logic [63:0] write_data = '0;                                //! weight write data
    logic        write_ready;                                    //! weight write ready
    logic        memory_idle;                                    //! memory idle
    logic [15:0] dropped_frames;                                 //! dropped frame count
    logic        config_error;                                   //! core: invalid projection hit
    bit          skip_membrane_check = 0;                        //! a clear may run right after this timestep
    logic [63:0] model_target_mask = '0;                         //! CORE_REG_SPIKE_TARGETS (0 = broadcast)

    int          errors = 0;                                     //! failed checks
    int          seed = 3;                                       //! random seed
    int          ready_percent = 70;                             //! core_out ready probability
    logic        done_seen = 0;                                  //! tick done seen

    // reference model
    int          model_neurons = 4;                              //! neurons in use
    int          model_bank [2048];                              //! accumulator banks, [bank * 1024 + neuron]
    int          model_persistent [1024];                        //! persistent accumulators
    int          model_membrane [1024];                          //! membranes
    int          model_scale [1024];                             //! input scale (Q8)
    int          model_bias [1024];                              //! bias
    bit          model_output [1024];                            //! output neuron
    // what the core sent this timestep
    int          sent_spike_ids [$];                             //! PKT_SPIKE entries
    int          sent_output_ids [$];                            //! PKT_OUT entries
    int          sent_frames [$];                                //! payload lengths, in order
    int          expected_spikes [$];                            //! model: PKT_SPIKE entries
    int          expected_outputs [$];                           //! model: PKT_OUT entries
    int          source_list [4];                                //! sources of the next send_spikes call
    int          source_count = 0;                               //! entries used in source_list
    snn_hdr_t    header;                                         //! current frame header
    int          beats_left = 0;                                 //! payload beats left in the frame

    snn_neuron_core #(.MAX_NEURONS(1024), .WEIGHT_DEPTH(1024), .SEND_WATCHDOG_CYCLES(50000)) dut (
        .i_clk(clk), .i_rst(rst), .i_node_id(8'd3),
        .i_core_in_tdata(in_data), .i_core_in_tlast(in_last), .i_core_in_tuser(in_user),
        .i_core_in_tvalid(in_valid), .o_core_in_tready(in_ready),
        .o_core_out_tdata(out_data), .o_core_out_tlast(out_last), .o_core_out_tvalid(out_valid),
        .i_core_out_tready(out_ready),
        .i_core_tick_pulse(tick), .i_core_tick_timestep(tick_timestep), .o_core_tick_done(tick_done),
        .o_core_timestep(),
        .i_weight_write_valid(write_valid), .i_weight_write_addr(write_addr), .i_weight_write_data(write_data),
        .o_weight_write_ready(write_ready), .o_weight_memory_idle(memory_idle),
        .o_dropped_frame_count(dropped_frames), .o_send_watchdog_pulse(), .o_config_error(config_error)
    );

    always #5 clk = ~clk;

    task automatic check(input bit condition, input string message);
        if (!condition) begin $display("%t ERROR: %s", $time, message); errors++; end
    endtask

    // ---------------- core_out monitor ----------------
    always @(posedge clk) begin : core_out_monitor
        if (tick_done) done_seen <= 1'b1;
        if (out_valid && out_ready) begin
            if (beats_left == 0) begin
                header = out_data;
                check(header.ptype == PKT_SPIKE || header.ptype == PKT_OUT, "unexpected frame type");
                check(header.src == 8'd3, "wrong src");
                if (header.ptype == PKT_OUT)       check(header.dst == 8'd0, "PKT_OUT: wrong dst");
                else if (model_target_mask == '0) check(header.dst == 8'hFF, "PKT_SPIKE: expected broadcast");
                else check(header.dst < 64 && model_target_mask[header.dst[5:0]], "PKT_SPIKE: dst not in the target mask");
                check(header.arg == tick_timestep, "frame timestep is not the current timestep");
                check(header.len != 0 && !out_last, "empty frame / tlast on header");
                beats_left = header.len;
                sent_frames.push_back(header.len);
            end else begin
                beats_left--;
                check(out_last == (beats_left == 0), "tlast does not match the header length");
                for (int entry = 0; entry < 2; entry++)
                    if (out_data[32*entry + 31]) begin
                        if (header.ptype == PKT_OUT) sent_output_ids.push_back(out_data[32*entry +: 31]);
                        else                         sent_spike_ids.push_back(out_data[32*entry +: 31]);
                    end else begin
                        check(entry == 1 && beats_left == 0, "padding entry before the end of the frame");
                    end
            end
        end
        out_ready <= ({$random(seed)} % 100) < ready_percent;
    end

    // ---------------- stimulus helpers ----------------
    task automatic write_word(input logic [63:0] address, input logic [63:0] data);
        @(negedge clk); write_valid = 1; write_addr = address; write_data = data;
        @(posedge clk); while (!write_ready) @(posedge clk);
        @(negedge clk); write_valid = 0;
    endtask

    task automatic send_beat(input logic [63:0] data, input logic last, input logic user);
        @(negedge clk);
        while ({$random(seed)} % 3 == 0) @(negedge clk);          // random gaps
        in_data = data; in_last = last; in_user = user; in_valid = 1;
        @(posedge clk); while (!in_ready) @(posedge clk);
        @(negedge clk); in_valid = 0; in_last = 0; in_user = 0;
    endtask

    //! Model: weights of network A
    function automatic void model_add(input int source, input int bank, input bit persistent);
        if (source >= 100 && source <= 103) begin
            if (persistent) model_persistent[0] += 64; else model_bank[(bank) * 1024 + (0)] += 64;
        end
        if (source >= 100 && source <= 101)
            for (int n = 1; n <= 3; n++)
                if (persistent) model_persistent[n] += 100; else model_bank[(bank) * 1024 + (n)] += 100;
    endfunction

    //! Sends one spike frame with the given sources (timestep tag t, or persistent) and updates the model
    task automatic send_spikes(input int timestep, input bit persistent, input bit abort);
        int beats = (source_count + 1) / 2;
        logic [63:0] beat;
        send_beat(mk_hdr(PKT_SPIKE, 8'hFF, 8'd1, 8'(beats), 32'(timestep)) | (64'(persistent) << (56 + FLAG_PERSISTENT)),
                  1'b0, 1'b0);
        for (int b = 0; b < beats; b++) begin
            beat = '0;
            for (int e = 0; e < 2; e++)
                if (2 * b + e < source_count) beat[32*e +: 32] = {1'b1, 31'(source_list[2 * b + e])};
            send_beat(beat, b == beats - 1, abort && b == beats - 1);
        end
        if (!abort) for (int i = 0; i < source_count; i++) model_add(source_list[i], (timestep + 1) % 2, persistent);
    endtask

    //! Compares what the core sent with the model (output list or spike list)
    task automatic compare_ids(input bit outputs, input string what);
        int got_size, expected_size, got, expected;
        got_size      = outputs ? sent_output_ids.size() : sent_spike_ids.size();
        expected_size = outputs ? expected_outputs.size() : expected_spikes.size();
        if (got_size != expected_size) begin
            check(0, $sformatf("%s: %0d sent, %0d expected", what, got_size, expected_size));
        end else begin
            for (int i = 0; i < got_size; i++) begin
                got      = outputs ? sent_output_ids[i] : sent_spike_ids[i];
                expected = outputs ? expected_outputs[i] : expected_spikes[i];
                if (got != expected) begin
                    check(0, $sformatf("%s: entry %0d is %0d, expected %0d", what, i, got, expected));
                    break;
                end
            end
        end
    endtask

    //! Runs timestep t on the core and on the model, compares spikes and membranes
    //! Starts timestep t on the model and the core (run_timestep_end waits and compares)
    task automatic run_timestep_begin(input int t);
        expected_spikes.delete(); expected_outputs.delete();
        // model
        for (int n = 0; n < model_neurons; n++) begin
            longint sum, current, decayed, candidate;
            sum       = model_bank[(t % 2) * 1024 + (n)] + model_persistent[n];
            current   = ((sum * model_scale[n]) >>> 8) + model_bias[n];
            decayed   = (longint'(model_membrane[n]) * 31130) >>> 15;
            candidate = decayed + current;
            if (candidate >= 256) begin
                model_membrane[n] = int'(candidate - 256);
                if (model_output[n]) expected_outputs.push_back(FIRST_ID + n);
                else                 expected_spikes.push_back(FIRST_ID + n);
            end else begin
                model_membrane[n] = int'(candidate);
            end
            model_bank[(t % 2) * 1024 + (n)] = 0;
        end
        if (model_target_mask != '0) begin                         // one copy of the spike list per target node
            int once [$];
            once = expected_spikes;
            expected_spikes.delete();
            for (int node = 0; node < 64; node++)
                if (model_target_mask[node]) foreach (once[i]) expected_spikes.push_back(once[i]);
        end
        // core
        sent_spike_ids.delete(); sent_output_ids.delete(); sent_frames.delete();
        @(negedge clk); tick = 1; tick_timestep = t; done_seen = 0;
        @(negedge clk); tick = 0;
    endtask

    //! Waits for the end of timestep t and compares spikes and membranes with the model
    task automatic run_timestep_end(input int t, input string stage);
        int cycles = 0;
        while (!done_seen && cycles < 200000) begin @(posedge clk); cycles++; end
        check(done_seen, {stage, ": no o_core_tick_done"});
        check(beats_left == 0, {stage, ": tick done before the last frame ended"});
        compare_ids(0, $sformatf("%s t=%0d spikes", stage, t));
        compare_ids(1, $sformatf("%s t=%0d outputs", stage, t));
        for (int n = 0; n < model_neurons && !skip_membrane_check; n++)
            check(dut.u_neuron_updater.u_membrane_ram.memory[n] == model_membrane[n],
                  $sformatf("%s t=%0d: membrane %0d = %0d, expected %0d", stage, t, n,
                            $signed(dut.u_neuron_updater.u_membrane_ram.memory[n]), model_membrane[n]));
    endtask

    task automatic run_timestep(input int t, input string stage);
        run_timestep_begin(t);
        run_timestep_end(t, stage);
    endtask

    //! Zeroes the model state (what a clear does to the core)
    task automatic clear_model();
        for (int n = 0; n < 1024; n++) begin
            model_bank[n] = 0; model_bank[1024 + n] = 0; model_persistent[n] = 0; model_membrane[n] = 0;
        end
    endtask

    task automatic clear_core();
        write_word(core_address(CORE_REGION_REGISTERS, CORE_REG_CONTROL), 64'd1);
        @(posedge clk); while (!memory_idle) @(posedge clk);
        for (int n = 0; n < 1024; n++) begin
            model_bank[(0) * 1024 + (n)] = 0; model_bank[(1) * 1024 + (n)] = 0; model_persistent[n] = 0; model_membrane[n] = 0;
        end
    endtask

    task automatic set_neuron(input int n, input int bias, input int scale, input bit is_output);
        write_word(core_address(CORE_REGION_NEURONS, 21'(n)), {31'd0, is_output, 16'(scale), 16'(bias)});
        model_bias[n] = bias; model_scale[n] = scale; model_output[n] = is_output;
    endtask

    initial begin : stimulus
        int dropped_before;
        repeat (5) @(negedge clk);
        rst = 0;
        wait (memory_idle);

        $display("STAGE 1: configure network A");
        write_word(core_address(CORE_REGION_REGISTERS, CORE_REG_NEURONS), {16'd0, 16'd4, 32'(FIRST_ID)});
        write_word(core_address(CORE_REGION_REGISTERS, CORE_REG_PROJECTION + 0), {32'd4, 32'd100});
        write_word(core_address(CORE_REGION_REGISTERS, CORE_REG_PROJECTION + 1), {16'd1, 16'd0, 32'd0});
        write_word(core_address(CORE_REGION_REGISTERS, CORE_REG_PROJECTION + 2), {32'd2, 32'd100});
        write_word(core_address(CORE_REGION_REGISTERS, CORE_REG_PROJECTION + 3), {16'd3, 16'd1, 32'd4});
        write_word(core_address(CORE_REGION_WEIGHTS, 0), {16'd64, 16'd64, 16'd64, 16'd64});      // P0: 4 sources x 1
        write_word(core_address(CORE_REGION_WEIGHTS, 1), {16'd100, 16'd100, 16'd100, 16'd100}); // P1: 2 sources x 3
        write_word(core_address(CORE_REGION_WEIGHTS, 2), {16'd0, 16'd0, 16'd100, 16'd100});
        set_neuron(0, 0, 256, 0);
        set_neuron(1, 0, 256, 0);
        set_neuron(2, 0, 128, 0);
        set_neuron(3, 0, 256, 1);

        $display("STAGE 2: no input -> no frames; then 4 spikes into one accumulator (forwarding)");
        run_timestep(0, "STAGE 2");
        source_list[0] = 100; source_list[1] = 101; source_list[2] = 102; source_list[3] = 103; source_count = 4; send_spikes(0, 0, 0);
        run_timestep(1, "STAGE 2");

        $display("STAGE 3: aborted frame is discarded, non-spike frame is dropped");
        dropped_before = dropped_frames;
        source_list[0] = 100; source_list[1] = 101; source_count = 2; send_spikes(1, 0, 1);
        send_beat(mk_hdr(PKT_WR, 8'd3, 8'd0, 8'd2, 32'd0), 1'b0, 1'b0);
        send_beat(64'hDEAD, 1'b0, 1'b0);
        send_beat(64'hBEEF, 1'b1, 1'b0);
        run_timestep(2, "STAGE 3");
        check(dropped_frames == dropped_before + 2, $sformatf("dropped frame count %0d, expected %0d", dropped_frames, dropped_before + 2));

        $display("STAGE 4: persistent input applies every timestep; spikes of t and persistent mixed");
        source_list[0] = 100; source_count = 1; send_spikes(0, 1, 0);
        for (int t = 3; t < 9; t++) begin
            if (t == 5) begin source_list[0] = 101; source_list[1] = 103; source_count = 2; send_spikes(4, 0, 0); end
            run_timestep(t, "STAGE 4");
        end

        $display("STAGE 5: clear removes membranes, accumulators and persistent input");
        source_list[0] = 100; source_list[1] = 101; source_count = 2; send_spikes(9, 0, 0);       // pending in bank 0 for t = 10: must be cleared too
        clear_core();
        for (int t = 10; t < 12; t++) run_timestep(t, "STAGE 5");

        $display("STAGE 6: spikes sent right after a clear (while it runs) survive it; a tick during a clear is not lost");
        write_word(core_address(CORE_REGION_REGISTERS, CORE_REG_CONTROL), 64'd1);
        for (int n = 0; n < 1024; n++) begin
            model_bank[(0) * 1024 + (n)] = 0; model_bank[(1) * 1024 + (n)] = 0; model_persistent[n] = 0; model_membrane[n] = 0;
        end
        source_list[0] = 100; source_list[1] = 101; source_count = 2; send_spikes(0, 1, 0);
        check(!memory_idle, "STAGE 6 needs the clear to be still running here");
        run_timestep(12, "STAGE 6");
        run_timestep(13, "STAGE 6");

        $display("STAGE 7: 600 neurons fire at once: frames of 510 + 80 spikes, then 10 outputs; back-pressure");
        ready_percent = 30;
        model_neurons = 600;
        write_word(core_address(CORE_REGION_REGISTERS, CORE_REG_NEURONS), {16'd0, 16'd600, 32'(FIRST_ID)});
        for (int n = 0; n < 600; n++) set_neuron(n, 300, 256, n >= 590);
        clear_core();
        run_timestep(14, "STAGE 7");
        check(sent_frames.size() == 3 && sent_frames[0] == 255 && sent_frames[1] == 40 && sent_frames[2] == 5,
              $sformatf("%0d frames sent, expected 3 of 255, 40 and 5 beats", sent_frames.size()));
        run_timestep(15, "STAGE 7");
        ready_percent = 70;

        $display("STAGE 8: illegal updater state self-heals (reset sweep), then works");
        force dut.u_neuron_updater.update_state[3:0] = 4'hF;
        @(posedge clk); #1;
        release dut.u_neuron_updater.update_state[3:0];
        repeat (2) @(posedge clk); #1;                            // FSM is in UPDATE_RESET / UPDATE_CLEAR now
        check(!memory_idle, "illegal state did not start the reset sweep");
        while (!memory_idle) @(posedge clk);
        for (int n = 0; n < 1024; n++) begin
            model_bank[(0) * 1024 + (n)] = 0; model_bank[(1) * 1024 + (n)] = 0; model_persistent[n] = 0; model_membrane[n] = 0;
        end
        run_timestep(16, "STAGE 8");

        $display("STAGE 9: clear + new persistent spikes while the core is stalled sending: the timestep finishes,");
        $display("         the clear runs after it and the new spikes survive the clear");
        ready_percent = 0;
        run_timestep_begin(17);
        wait (dut.u_neuron_updater.update_state == dut.u_neuron_updater.UPDATE_SEND_HEADER);
        repeat (20) @(posedge clk);
        write_word(core_address(CORE_REGION_REGISTERS, CORE_REG_CONTROL), 64'd1);
        clear_model();
        source_list[0] = 100; source_list[1] = 101; source_count = 2; send_spikes(0, 1, 0);
        repeat (50) @(posedge clk);
        check(dut.u_synapse_accumulator.accumulate_state != dut.u_synapse_accumulator.ACCUMULATE_SYNAPSES,
              "STAGE 9: spikes after the clear were accumulated before the clear swept");
        ready_percent = 70;
        skip_membrane_check = 1;
        run_timestep_end(17, "STAGE 9");
        skip_membrane_check = 0;
        @(posedge clk); while (!memory_idle) @(posedge clk);
        run_timestep(18, "STAGE 9");

        $display("STAGE 10: a persistent frame arriving while the core is stalled sending is accumulated (input never blocked)");
        ready_percent = 0;
        run_timestep_begin(19);
        wait (dut.u_neuron_updater.update_state == dut.u_neuron_updater.UPDATE_SEND_HEADER);
        source_list[0] = 102; source_count = 1; send_spikes(0, 1, 0);
        source_list[0] = 100; source_count = 1; send_spikes(19, 0, 0);
        repeat (100) @(posedge clk);
        check(dut.input_pending == 3'b000 && !dut.accumulator_busy,
              "STAGE 10: input still pending while the core waits on core_out");
        ready_percent = 70;
        run_timestep_end(19, "STAGE 10");
        run_timestep(20, "STAGE 10");

        $display("STAGE 11: a projection that does not fit is ignored and reported");
        check(!config_error, "STAGE 11: o_config_error set before any bad projection");
        write_word(core_address(CORE_REGION_REGISTERS, CORE_REG_PROJECTION + 4), {32'd1, 32'd200});
        write_word(core_address(CORE_REGION_REGISTERS, CORE_REG_PROJECTION + 5), {16'd20, 16'd590, 32'd8});  // 590 + 20 > 600
        source_list[0] = 200; source_count = 1; send_spikes(20, 0, 0);
        run_timestep(21, "STAGE 11");
        check(config_error, "STAGE 11: o_config_error not set by a projection past the neuron count");

        $display("STAGE 12: spike target mask: one unicast copy of the spike frames per target node (5 and 9)");
        model_target_mask = (64'd1 << 5) | (64'd1 << 9);
        write_word(core_address(CORE_REGION_REGISTERS, CORE_REG_SPIKE_TARGETS), model_target_mask);
        run_timestep(22, "STAGE 12");
        check(sent_frames.size() == 5 && sent_frames[0] == 255 && sent_frames[1] == 40 && sent_frames[2] == 255 &&
              sent_frames[3] == 40 && sent_frames[4] == 5,
              $sformatf("STAGE 12: %0d frames, expected 255+40 beats to node 5, 255+40 to node 9, 5 outputs", sent_frames.size()));
        model_target_mask = '0;
        write_word(core_address(CORE_REGION_REGISTERS, CORE_REG_SPIKE_TARGETS), 64'd0);
        run_timestep(23, "STAGE 12");

        if (errors == 0) $display("TEST PASSED");
        else             $display("TEST FAILED: %0d errors", errors);
        $finish;
    end
endmodule
