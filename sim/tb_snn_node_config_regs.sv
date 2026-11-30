// ---------------------------------------------------------------------------
// tb_snn_node_config_regs - AXI4-Lite register block test
// Checks reset values, RW/RO behaviour, byte strobes, aw/w arriving in
// either order, the derived fields (busy, neurons_free, 70% memory flag),
// enumeration override, the self-clearing soft reset, the watchdog
// supervisor (sticky events, simultaneous-event counting, W1C, irq enable)
// recovery of the AXI-Lite FSMs from illegal states and a synchronous reset
// mid-run (CONFIG_RESET restores every reset value).
// ---------------------------------------------------------------------------
`timescale 1ns/1ps
module tb_snn_node_config_regs;
    localparam logic [31:0] NCAP = 32'd1024;
    localparam logic [31:0] SCAP = 32'd1048576;

    logic clk = 0, rst = 1;
    always #5 clk = ~clk;

    logic [7:0]  awaddr = 0, araddr = 0;
    logic        awvalid = 0, wvalid = 0, bready = 0, arvalid = 0, rready = 0;
    logic [31:0] wdata = 0;
    logic [3:0]  wstrb = 0;
    logic        awready, wready, bvalid, arready, rvalid;
    logic [1:0]  bresp, rresp;
    logic [31:0] rdata;

    logic        enum_wr = 0;
    logic [7:0]  enum_id = 0, enum_n = 0;
    logic        ctl_wr = 0;
    logic [31:0] ctl_job = 0, ctl_neur = 0, ctl_syn = 0;
    logic        mid_ts = 0;
    logic [31:0] tstep = 32'd1234;
    logic [2:0]  links = 3'b101;
    logic [15:0] watchdog_pulses = 16'h0;
    logic        irq;

    logic [7:0]  node_id, num_nodes;
    logic        is_master, id_valid, node_enable, soft_reset, busy, over;
    logic [31:0] job_id, nfree;

    snn_node_config_regs #(.NEURON_CAPACITY(NCAP), .SYNAPSE_CAPACITY(SCAP), .BRAM_SIZE_KIB(32'd4320),
                           .DDR_SIZE_MIB(32'd2048), .NUM_LINKS(3), .IS_MASTER_DEFAULT(1'b1)) dut (
        .i_clk(clk), .i_rst(rst),
        .i_s_axi_awaddr(awaddr), .i_s_axi_awvalid(awvalid), .o_s_axi_awready(awready),
        .i_s_axi_wdata(wdata), .i_s_axi_wstrb(wstrb), .i_s_axi_wvalid(wvalid), .o_s_axi_wready(wready),
        .o_s_axi_bresp(bresp), .o_s_axi_bvalid(bvalid), .i_s_axi_bready(bready),
        .i_s_axi_araddr(araddr), .i_s_axi_arvalid(arvalid), .o_s_axi_arready(arready),
        .o_s_axi_rdata(rdata), .o_s_axi_rresp(rresp), .o_s_axi_rvalid(rvalid), .i_s_axi_rready(rready),
        .i_enumeration_write(enum_wr), .i_enumeration_node_id(enum_id), .i_enumeration_num_nodes(enum_n),
        .i_job_assign_write(ctl_wr), .i_job_assign_job_id(ctl_job), .i_job_assign_neurons_used(ctl_neur),
        .i_job_assign_synapses_used(ctl_syn),
        .i_core_mid_timestep(mid_ts), .i_core_timestep(tstep), .i_link_up(links), .i_side_a_count(8'd3), .i_side_b_count(8'd2),
        .i_watchdog_event_pulses(watchdog_pulses), .o_irq(irq),
        .o_node_id(node_id), .o_num_nodes(num_nodes), .o_is_master(is_master), .o_id_valid(id_valid),
        .o_node_enable(node_enable), .o_soft_reset_pulse(soft_reset), .o_busy(busy), .o_job_id(job_id),
        .o_neurons_free(nfree), .o_synapses_over_threshold(over));

    // ---------------- AXI-Lite master tasks ----------------
    // order: 0 = aw and w together, 1 = w first, 2 = aw first
    task automatic axw(input logic [7:0] a, input logic [31:0] d,
                       input logic [3:0] s = 4'hF, input int order = 0);
        bit aw_done, w_done;
        aw_done = 0; w_done = 0;
        #1;
        awaddr = a; wdata = d; wstrb = s;
        if (order != 1) awvalid = 1;
        if (order != 2) wvalid = 1;
        while (!(aw_done && w_done)) begin
            @(posedge clk);
            if (awvalid && awready) aw_done = 1;
            if (wvalid && wready)   w_done  = 1;
            #1;
            if (aw_done) awvalid = 0;
            if (w_done)  wvalid  = 0;
            if (order == 1 && w_done && !aw_done) awvalid = 1;
            if (order == 2 && aw_done && !w_done) wvalid  = 1;
        end
        bready = 1;
        @(posedge clk);
        while (!bvalid) @(posedge clk);
        if (bresp != 2'b00) $display("ERROR: bresp=%b", bresp);
        #1 bready = 0;
    endtask

    task automatic axr(input logic [7:0] a, output logic [31:0] d);
        #1;
        araddr = a; arvalid = 1;
        @(posedge clk);
        while (!arready) @(posedge clk);
        #1 arvalid = 0; rready = 1;
        @(posedge clk);
        while (!rvalid) @(posedge clk);
        d = rdata;
        #1 rready = 0;
    endtask

    int fails = 0;
    task automatic expect_reg(input logic [7:0] a, input logic [31:0] exp_v, input string name);
        logic [31:0] v;
        axr(a, v);
        if (v !== exp_v) begin
            fails++;
            $display("FAIL %-28s @0x%02h read 0x%08h expected 0x%08h", name, a, v, exp_v);
        end else
            $display("ok   %-28s @0x%02h = 0x%08h", name, a, v);
    endtask

    task automatic expect_sig(input logic cond, input string name);
        if (!cond) begin fails++; $display("FAIL %s", name); end
        else $display("ok   %s", name);
    endtask

    logic saw_soft_reset = 0;
    always @(posedge clk) if (soft_reset) saw_soft_reset <= 1;

    initial begin
        repeat (4) @(posedge clk);
        #1 rst = 0;

        // ----- reset values / build-time constants -----
        expect_reg(8'h00, 32'h534E4E31, "MAGIC");
        expect_reg(8'h04, 32'h00030000, "VERSION");
        expect_reg(8'h54, 32'h00000203, "CHAIN_LAYOUT = {side B 2, side A 3}");
        expect_reg(8'h08, NCAP,         "NEURON_CAP");
        expect_reg(8'h0C, SCAP,         "SYNAPSE_CAP");
        expect_reg(8'h10, 32'd4320,     "BRAM_KB");
        expect_reg(8'h14, 32'd2048,     "DDR_MB");
        expect_reg(8'h18, 32'h000101FF, "NODE_CFG reset (id FF, n=1, master)");
        expect_reg(8'h2C, 32'd70,       "MEM_THRESH reset = 70");
        expect_reg(8'h34, NCAP,         "NEURONS_FREE = cap at reset");
        expect_reg(8'h38, 32'd1234,     "TIMESTEP passthrough");
        expect_reg(8'h40, 32'h5,        "LINK_UP");
        expect_reg(8'h44, 32'd3,        "NUM_LINKS");
        expect_reg(8'h80, 32'h0,        "unmapped reads 0");

        // ----- RO registers ignore writes -----
        axw(8'h08, 32'hDEADBEEF);
        expect_reg(8'h08, NCAP, "NEURON_CAP not writable");

        // ----- NODE_CFG, all three aw/w orderings -----
        axw(8'h18, 32'h0000_0503, 4'hF, 0);
        expect_reg(8'h18, 32'h0000_0503, "NODE_CFG id=3 n=5 daughter");
        expect_sig(node_id == 3 && num_nodes == 5 && !is_master, "node_id/num_nodes/is_master outputs");
        axw(8'h3C, 32'h1111_1111, 4'hF, 1);
        expect_reg(8'h3C, 32'h1111_1111, "SCRATCH write (w before aw)");
        axw(8'h3C, 32'h2222_2222, 4'hF, 2);
        expect_reg(8'h3C, 32'h2222_2222, "SCRATCH write (aw before w)");

        // ----- byte strobes -----
        axw(8'h3C, 32'hFFFF_FFFF);
        axw(8'h3C, 32'h0000_AB00, 4'b0010);
        expect_reg(8'h3C, 32'hFFFF_ABFF, "SCRATCH byte-lane strobe");
        axw(8'h18, 32'hFFFF_FFFF);
        expect_reg(8'h18, 32'h0003_FFFF, "NODE_CFG reserved bits stay 0");

        // ----- neurons free -----
        axw(8'h24, 32'd1000);
        expect_reg(8'h34, 32'd24, "NEURONS_FREE = 1024-1000");
        axw(8'h24, 32'd2000);
        expect_reg(8'h34, 32'd0, "NEURONS_FREE saturates at 0");

        // ----- 70% memory threshold: 70% of 1048576 = 734003.2 -----
        axw(8'h28, 32'd734003);
        expect_reg(8'h30, 32'h0000_0018, "STATUS below 70% (bit2=0)");
        axw(8'h28, 32'd734004);
        expect_reg(8'h30, 32'h0000_001C, "STATUS at 70% (bit2=1)");
        expect_sig(over, "syn_over_threshold output");
        axw(8'h2C, 32'd90);
        expect_reg(8'h30, 32'h0000_0018, "threshold raised to 90% clears flag");

        // ----- busy / job ownership / mid-timestep -----
        axw(8'h20, 32'd7);
        mid_ts = 1;
        expect_reg(8'h30, 32'h0000_001B, "STATUS busy + mid_timestep");
        expect_sig(busy && job_id == 7, "busy output follows JOB_ID");
        axw(8'h20, 32'd0);
        mid_ts = 0;
        expect_sig(!busy, "JOB_ID=0 frees node");

        // ----- enable + soft reset -----
        axw(8'h1C, 32'h3);
        expect_reg(8'h1C, 32'h1, "CTRL enable set, soft_reset self-clears");
        expect_sig(node_enable && saw_soft_reset, "enable output + soft_reset pulse seen");

        // ----- enumeration override -----
        @(posedge clk); #1 enum_wr = 1; enum_id = 8'd9; enum_n = 8'd12;
        @(posedge clk); #1 enum_wr = 0;
        expect_reg(8'h18, 32'h0003_0C09, "enumeration sets id=9 n=12 id_valid");
        expect_sig(id_valid && node_id == 9, "id_valid output");

        // ----- JOB_ASSIGN from the network -----
        @(posedge clk); #1 ctl_wr = 1; ctl_job = 32'd42; ctl_neur = 32'd100; ctl_syn = 32'd5000;
        @(posedge clk); #1 ctl_wr = 0;
        expect_reg(8'h20, 32'd42,  "network JOB_ASSIGN sets JOB_ID");
        expect_reg(8'h34, NCAP - 100, "network JOB_ASSIGN sets NEURONS_USED");
        expect_reg(8'h28, 32'd5000, "network JOB_ASSIGN sets SYN_USED");
        expect_sig(busy, "node busy after JOB_ASSIGN");

        // ----- watchdog supervisor -----
        expect_reg(8'h48, 32'h0, "WDOG_EVENTS empty at start");
        @(posedge clk); #1 watchdog_pulses = 16'h0005;            // two sources at once
        @(posedge clk); #1 watchdog_pulses = 16'h0000;
        @(posedge clk); #1 watchdog_pulses = 16'h0100;
        @(posedge clk); #1 watchdog_pulses = 16'h0000;
        expect_reg(8'h48, 32'h0105, "WDOG_EVENTS sticky per source");
        expect_reg(8'h4C, 32'd3,    "WDOG_COUNT counts simultaneous events");
        expect_reg(8'h30, 32'h0000_0079, "STATUS bit6 = some watchdog fired");
        expect_sig(!irq, "no irq while WDOG_IRQ_EN = 0");
        axw(8'h50, 32'h0100);
        expect_sig(irq, "irq once source 8 is enabled");
        axw(8'h48, 32'h0100);                              // W1C source 8
        expect_reg(8'h48, 32'h0005, "W1C clears only the written bits");
        expect_sig(!irq, "irq drops after clearing");
        expect_reg(8'h4C, 32'd3, "WDOG_COUNT is not cleared by W1C");

        // ----- AXI-Lite FSMs recover from illegal states -----
        force dut.u_axi_lite_slave.write_state[2:0] = 3'b111;
        @(posedge clk); #1 release dut.u_axi_lite_slave.write_state[2:0];
        force dut.u_axi_lite_slave.read_state[0:0] = 1'b1;
        @(posedge clk); #1 release dut.u_axi_lite_slave.read_state[0:0];
        rready = 1; bready = 1;
        repeat (3) @(posedge clk);
        #1 rready = 0; bready = 0;
        expect_reg(8'h00, 32'h534E4E31, "AXI-Lite works after forced bad states");
        axw(8'h3C, 32'h1234_5678);
        expect_reg(8'h3C, 32'h1234_5678, "AXI-Lite writes work after forced bad states");

        // ----- synchronous reset mid-run: CONFIG_RESET restores every reset value -----
        saw_soft_reset = 0;
        @(posedge clk); #1 rst = 1;
        repeat (3) @(posedge clk);
        #1 rst = 0;
        expect_reg(8'h18, 32'h000101FF, "NODE_CFG back to reset value after rst");
        expect_reg(8'h3C, 32'h0,        "SCRATCH cleared by rst");
        expect_reg(8'h2C, 32'd70,       "MEM_THRESH back to 70 after rst");
        expect_reg(8'h48, 32'h0,        "WDOG_EVENTS cleared by rst");
        expect_reg(8'h4C, 32'h0,        "WDOG_COUNT cleared by rst");
        expect_sig(!busy && job_id == 0 && !node_enable && !irq && nfree == NCAP,
                   "outputs at reset values after rst");
        expect_sig(!saw_soft_reset, "rst does not produce a soft_reset pulse");

        if (fails == 0) $display("TEST PASSED: tb_snn_node_config_regs");
        else            $display("TEST FAILED: tb_snn_node_config_regs (%0d failures)", fails);
        $finish;
    end

    initial begin #200000; $display("TEST FAILED: tb_snn_node_config_regs timeout"); $finish; end
endmodule
