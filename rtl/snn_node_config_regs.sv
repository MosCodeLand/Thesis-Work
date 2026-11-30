// ---------------------------------------------------------------------------
// snn_node_config_regs - per-FPGA configuration / status registers
//                        (AXI4-Lite slave) + watchdog supervisor
// ---------------------------------------------------------------------------
//! Per-FPGA configuration / status registers (AXI4-Lite slave) and the
//! node's watchdog supervisor. The AXI4-Lite handshakes are in
//! snn_axi_lite_slave.
//!
//! FSM (config_state): CONFIG_RESET (held while rst is high; every register
//! at its reset value, no soft_reset_pulse) -> CONFIG_RUN (registers live).
//!
//! Three kinds of field, kept deliberately separate:
//! - BUILD-TIME (RO): facts fixed by the bitstream: neuron capacity, weight
//!   capacity, on-chip RAM, DDR, link count. Read, never set.
//! - CONFIG (RW): written by the master's control software or by the network
//!   (enumeration, JOB_ASSIGN): node ID, node count, master flag, job
//!   ownership, resources in use, threshold.
//! - STATUS (RO): live hardware state: busy, mid-timestep, links up, over
//!   memory threshold, current timestep, watchdog events.
//!
//! Watchdog supervisor: every watchdog in the node reports here
//! (watchdog_event_pulses, one bit per source, 1-cycle pulses). Events are
//! latched in WDOG_EVENTS (sticky, write 1 to clear), counted in WDOG_COUNT,
//! and raise irq for sources enabled in WDOG_IRQ_EN.
//!
//! Register map (byte offsets, 32-bit)
//!   0x00 MAGIC        RO  0x534E4E31 ("SNN1")
//!   0x04 VERSION      RO  0x00030000 (3 = master anywhere in the chain)
//!   0x08 NEURON_CAP   RO  neurons this bitstream can host
//!   0x0C SYNAPSE_CAP  RO  weights this node can store
//!   0x10 BRAM_KB      RO  on-chip RAM available to the SNN core (KiB)
//!   0x14 DDR_MB       RO  external DDR available to the SNN core (MiB)
//!   0x18 NODE_CFG     RW  [7:0] node_id [15:8] num_nodes [16] is_master [17] id_valid
//!   0x1C CTRL         RW  [0] enable  [1] soft_reset (write 1, self-clearing)
//!   0x20 JOB_ID       RW  job owning this node, 0 = free (busy = JOB_ID != 0)
//!   0x24 NEURONS_USED RW
//!   0x28 SYN_USED     RW
//!   0x2C MEM_THRESH   RW  [7:0] fill threshold in percent (reset 70)
//!   0x30 STATUS       RO  [0] busy [1] mid_timestep [2] syn_over_threshold
//!                         [3] id_valid [4] is_master [5] enable [6] any watchdog event
//!   0x34 NEURONS_FREE RO  NEURON_CAP - NEURONS_USED (saturating)
//!   0x38 TIMESTEP     RO
//!   0x3C SCRATCH      RW
//!   0x40 LINK_UP      RO
//!   0x44 NUM_LINKS    RO
//!   0x48 WDOG_EVENTS  RO/W1C  sticky, one bit per watchdog source (see snn_node_top)
//!   0x4C WDOG_COUNT   RO  total watchdog events since reset (saturating)
//!   0x50 WDOG_IRQ_EN  RW  irq enable per source
//!   0x54 CHAIN_LAYOUT RO  [7:0] boards on the master's link A side [15:8] boards on its link B side
`timescale 1ns/1ps
module snn_node_config_regs #(
    parameter logic [31:0] NEURON_CAPACITY   = 32'd1024,     //! neurons this bitstream can host (NEURON_CAP)
    parameter logic [31:0] SYNAPSE_CAPACITY  = 32'd1048576,  //! weights this node can store (SYNAPSE_CAP)
    parameter logic [31:0] BRAM_SIZE_KIB     = 32'd4320,     //! on-chip RAM for the SNN core, KiB (BRAM_KB)
    parameter logic [31:0] DDR_SIZE_MIB      = 32'd0,        //! external DDR for the SNN core, MiB (DDR_MB)
    parameter int          NUM_LINKS         = 2,            //! number of chain links (width of link_up)
    parameter bit          IS_MASTER_DEFAULT = 1'b0,         //! reset value of NODE_CFG.is_master
    parameter int          NUM_WATCHDOGS     = 16            //! watchdog event sources (1..31)
)(
    // ---------------- I/O ----------------
    input  logic                     i_clk,                     //! system clock
    input  logic                     i_rst,                     //! synchronous reset, active high
    // AXI4-Lite slave
    input  logic [7:0]               i_s_axi_awaddr,            //! write byte address
    input  logic                     i_s_axi_awvalid,           //! write address valid
    output logic                     o_s_axi_awready,           //! write address ready
    input  logic [31:0]              i_s_axi_wdata,             //! write data
    input  logic [3:0]               i_s_axi_wstrb,             //! write byte strobes
    input  logic                     i_s_axi_wvalid,            //! write data valid
    output logic                     o_s_axi_wready,            //! write data ready
    output logic [1:0]               o_s_axi_bresp,             //! write response, always OKAY
    output logic                     o_s_axi_bvalid,            //! write response valid
    input  logic                     i_s_axi_bready,            //! write response ready
    input  logic [7:0]               i_s_axi_araddr,            //! read byte address
    input  logic                     i_s_axi_arvalid,           //! read address valid
    output logic                     o_s_axi_arready,           //! read address ready
    output logic [31:0]              o_s_axi_rdata,             //! read data
    output logic [1:0]               o_s_axi_rresp,             //! read response, always OKAY
    output logic                     o_s_axi_rvalid,            //! read data valid
    input  logic                     i_s_axi_rready,            //! read data ready
    // from network enumeration
    input  logic                     i_enumeration_write,       //! 1-cycle: enumeration assigned this node's ID
    input  logic [7:0]               i_enumeration_node_id,     //! enumerated node ID
    input  logic [7:0]               i_enumeration_num_nodes,   //! enumerated number of nodes in the chain
    // from the node controller (JOB_ASSIGN / JOB_RELEASE packets from the master)
    input  logic                     i_job_assign_write,        //! 1-cycle: load the three job fields below
    input  logic [31:0]              i_job_assign_job_id,       //! job owning this node (0 = released)
    input  logic [31:0]              i_job_assign_neurons_used, //! neurons used by the job
    input  logic [31:0]              i_job_assign_synapses_used,//! synapses (weights) used by the job
    // from the neuron core / links
    input  logic                     i_core_mid_timestep,       //! neuron core is inside a timestep
    input  logic [31:0]              i_core_timestep,           //! neuron core's current timestep
    input  logic [NUM_LINKS-1:0]     i_link_up,                 //! per link: link is up
    input  logic [7:0]               i_side_a_count,            //! chain layout: boards on the master's link A side (CHAIN_LAYOUT)
    input  logic [7:0]               i_side_b_count,            //! chain layout: boards on the master's link B side (CHAIN_LAYOUT)
    // watchdog events from every block in the node
    input  logic [NUM_WATCHDOGS-1:0] i_watchdog_event_pulses,   //! per source: 1-cycle pulse, that watchdog expired
    // to the rest of the node
    output logic [7:0]               o_node_id,                 //! NODE_CFG[7:0] node ID (flip-flops)
    output logic [7:0]               o_num_nodes,               //! NODE_CFG[15:8] number of nodes (flip-flops)
    output logic                     o_is_master,               //! NODE_CFG[16] this node is the master (flip-flop)
    output logic                     o_id_valid,                //! NODE_CFG[17] node ID is valid (flip-flop)
    output logic                     o_node_enable,             //! CTRL[0] enable (flip-flop)
    output logic                     o_soft_reset_pulse,        //! 1-cycle pulse: software wrote CTRL[1] = 1
    output logic                     o_busy,                    //! JOB_ID != 0 (registered, 1 cycle after JOB_ID)
    output logic [31:0]              o_job_id,                  //! JOB_ID (flip-flops)
    output logic [31:0]              o_neurons_free,            //! NEURONS_FREE (registered, 1 cycle after NEURONS_USED)
    output logic                     o_synapses_over_threshold, //! SYN_USED >= MEM_THRESH percent of SYNAPSE_CAP (flip-flop)
    output logic                     o_irq                      //! interrupt: an enabled watchdog event is pending (registered)
);
    // ---------------- Signals ----------------
    typedef enum logic {CONFIG_RESET, CONFIG_RUN} config_state_e;   //! register block FSM states
    (* fsm_safe_state = "reset_state" *)
    config_state_e config_state = CONFIG_RESET;  //! register block FSM current state
    config_state_e config_next_state;            //! register block FSM next state (combinational)
    logic          config_in_reset;              //! FSM is in CONFIG_RESET: registers at their reset values

    localparam logic [5:0] REG_MAGIC        = 6'h00;  //! word index of MAGIC
    localparam logic [5:0] REG_VERSION      = 6'h01;  //! word index of VERSION
    localparam logic [5:0] REG_NEURON_CAP   = 6'h02;  //! word index of NEURON_CAP
    localparam logic [5:0] REG_SYNAPSE_CAP  = 6'h03;  //! word index of SYNAPSE_CAP
    localparam logic [5:0] REG_BRAM_KB      = 6'h04;  //! word index of BRAM_KB
    localparam logic [5:0] REG_DDR_MB       = 6'h05;  //! word index of DDR_MB
    localparam logic [5:0] REG_NODE_CFG     = 6'h06;  //! word index of NODE_CFG
    localparam logic [5:0] REG_CTRL         = 6'h07;  //! word index of CTRL
    localparam logic [5:0] REG_JOB_ID       = 6'h08;  //! word index of JOB_ID
    localparam logic [5:0] REG_NEURONS_USED = 6'h09;  //! word index of NEURONS_USED
    localparam logic [5:0] REG_SYN_USED     = 6'h0A;  //! word index of SYN_USED
    localparam logic [5:0] REG_MEM_THRESH   = 6'h0B;  //! word index of MEM_THRESH
    localparam logic [5:0] REG_STATUS       = 6'h0C;  //! word index of STATUS
    localparam logic [5:0] REG_NEURONS_FREE = 6'h0D;  //! word index of NEURONS_FREE
    localparam logic [5:0] REG_TIMESTEP     = 6'h0E;  //! word index of TIMESTEP
    localparam logic [5:0] REG_SCRATCH      = 6'h0F;  //! word index of SCRATCH
    localparam logic [5:0] REG_LINK_UP      = 6'h10;  //! word index of LINK_UP
    localparam logic [5:0] REG_NUM_LINKS    = 6'h11;  //! word index of NUM_LINKS
    localparam logic [5:0] REG_WDOG_EVENTS  = 6'h12;  //! word index of WDOG_EVENTS
    localparam logic [5:0] REG_WDOG_COUNT   = 6'h13;  //! word index of WDOG_COUNT
    localparam logic [5:0] REG_WDOG_IRQ_EN  = 6'h14;  //! word index of WDOG_IRQ_EN
    localparam logic [5:0] REG_CHAIN_LAYOUT = 6'h15;  //! word index of CHAIN_LAYOUT

    localparam logic [31:0] MAGIC_VALUE   = 32'h534E_4E31;  //! MAGIC register value ("SNN1")
    localparam logic [31:0] VERSION_VALUE = 32'h0003_0000;  //! VERSION register value

    // register bus from the AXI4-Lite slave
    logic        register_write_pulse;           //! 1-cycle: apply a register write
    logic [5:0]  register_write_index;           //! word index of the write
    logic [31:0] register_write_data;            //! write data
    logic [3:0]  register_write_strobe;          //! write byte enables
    logic [5:0]  register_read_index;            //! word index of the read
    logic [31:0] register_read_data;             //! read data (combinational mux)

    // CONFIG registers
    logic [31:0] node_config;                    //! NODE_CFG: [7:0] id [15:8] num_nodes [16] is_master [17] id_valid
    logic        control_enable;                 //! CTRL[0] enable
    logic [31:0] assigned_job_id;                //! JOB_ID: job owning this node, 0 = free
    logic [31:0] neurons_used;                   //! NEURONS_USED
    logic [31:0] synapses_used;                  //! SYN_USED
    logic [7:0]  fill_threshold_percent;         //! MEM_THRESH: synapse fill threshold in percent
    logic [31:0] scratch;                        //! SCRATCH: free software register

    // watchdog supervisor
    logic [31:0] watchdog_events;                //! WDOG_EVENTS: sticky per-source event bits (W1C)
    logic [31:0] watchdog_event_count;           //! WDOG_COUNT: events since reset (saturating)
    logic [31:0] watchdog_irq_enable;            //! WDOG_IRQ_EN: irq enable per source
    logic [4:0]  watchdog_events_this_cycle;     //! number of sources firing this cycle (several at once possible)
    logic [31:0] watchdog_events_cleared;        //! WDOG_EVENTS after this cycle's W1C write (if any)

    // derived values
    logic        node_busy;                      //! JOB_ID != 0
    logic [31:0] neurons_free_value;             //! NEURON_CAPACITY - NEURONS_USED, saturating at 0
    logic [47:0] synapses_used_times_100;        //! SYN_USED * 100
    logic [47:0] synapse_threshold_product;      //! SYNAPSE_CAPACITY * MEM_THRESH (compare without a divider)
    logic        synapses_over_threshold_reg;    //! output register for synapses_over_threshold (STATUS[2])
    logic        soft_reset_reg;                 //! output register for soft_reset_pulse
    logic        busy_reg;                       //! output register for busy
    logic [31:0] neurons_free_reg;               //! output register for neurons_free
    logic        irq_reg;                        //! output register for irq

    //! Merge new_value into old_value on the byte lanes enabled in strobe
    function automatic logic [31:0] apply_byte_strobes(input logic [31:0] old_value,
                                                       input logic [31:0] new_value,
                                                       input logic [3:0]  strobe);
        logic [31:0] merged;
        for (int k = 0; k < 4; k++) merged[8*k +: 8] = strobe[k] ? new_value[8*k +: 8] : old_value[8*k +: 8];
        return merged;
    endfunction

    // ---------------- AXI-Lite front end ----------------
    snn_axi_lite_slave #(.ADDR_WIDTH(8)) u_axi_lite_slave (
        .i_clk(i_clk), .i_rst(i_rst),
        .i_s_axi_awaddr(i_s_axi_awaddr), .i_s_axi_awvalid(i_s_axi_awvalid), .o_s_axi_awready(o_s_axi_awready),
        .i_s_axi_wdata(i_s_axi_wdata), .i_s_axi_wstrb(i_s_axi_wstrb), .i_s_axi_wvalid(i_s_axi_wvalid),
        .o_s_axi_wready(o_s_axi_wready), .o_s_axi_bresp(o_s_axi_bresp), .o_s_axi_bvalid(o_s_axi_bvalid),
        .i_s_axi_bready(i_s_axi_bready), .i_s_axi_araddr(i_s_axi_araddr), .i_s_axi_arvalid(i_s_axi_arvalid),
        .o_s_axi_arready(o_s_axi_arready), .o_s_axi_rdata(o_s_axi_rdata), .o_s_axi_rresp(o_s_axi_rresp),
        .o_s_axi_rvalid(o_s_axi_rvalid), .i_s_axi_rready(i_s_axi_rready),
        .o_register_write_pulse(register_write_pulse), .o_register_write_index(register_write_index),
        .o_register_write_data(register_write_data), .o_register_write_strobe(register_write_strobe),
        .o_register_read_index(register_read_index), .i_register_read_data(register_read_data));

    // ---------------- Assigns ----------------
    assign config_in_reset           = (config_state == CONFIG_RESET);
    assign node_busy                 = (assigned_job_id != '0);
    assign neurons_free_value        = (neurons_used >= NEURON_CAPACITY) ? '0 : (NEURON_CAPACITY - neurons_used);
    // used*100 >= capacity*percent (no divider needed)
    assign synapses_used_times_100   = 48'(synapses_used) * 48'd100;
    assign synapse_threshold_product = 48'(SYNAPSE_CAPACITY) * 48'(fill_threshold_percent);
    // W1C first; new events are ORed in afterwards, so they win
    assign watchdog_events_cleared   = (register_write_pulse && register_write_index == REG_WDOG_EVENTS)
                                     ? (watchdog_events & ~apply_byte_strobes(32'd0, register_write_data,
                                                                              register_write_strobe))
                                     : watchdog_events;

    //! Count the watchdog sources firing this cycle
    always_comb begin : count_watchdog_events
        watchdog_events_this_cycle = '0;
        for (int k = 0; k < NUM_WATCHDOGS; k++)
            watchdog_events_this_cycle = watchdog_events_this_cycle + i_watchdog_event_pulses[k];
    end

    // ---------------- FSM: config ----------------
    //! Next-state logic: stay by default; reset has priority, then the transitions
    always_comb begin : config_next_state_logic
        config_next_state = config_state;
        if (i_rst) config_next_state = CONFIG_RESET;
        else case (config_state)
            CONFIG_RESET: config_next_state = CONFIG_RUN;      // leave reset once rst is low
            CONFIG_RUN:   config_next_state = CONFIG_RUN;
            default:      config_next_state = CONFIG_RESET;    // self-healing
        endcase
    end

    //! Register block FSM state register
    always_ff @(posedge i_clk) begin : config_state_register
        config_state <= config_next_state;
    end

    // ---------------- State outputs: node identity ----------------
    //! NODE_CFG: software write (reserved bits forced to 0); enumeration wins
    always_ff @(posedge i_clk) begin : node_identity_register
        if (config_in_reset) begin
            node_config <= {14'd0, 1'b0, IS_MASTER_DEFAULT, 8'd1, 8'hFF};
        end else begin
            if (register_write_pulse && register_write_index == REG_NODE_CFG)
                node_config <= apply_byte_strobes(node_config, register_write_data, register_write_strobe)
                               & 32'h0003_FFFF;
            if (i_enumeration_write) begin
                node_config[7:0]  <= i_enumeration_node_id;
                node_config[15:8] <= i_enumeration_num_nodes;
                node_config[17]   <= 1'b1;
            end
        end
    end

    // ---------------- State outputs: control ----------------
    //! CTRL: enable bit and the self-clearing soft reset pulse
    always_ff @(posedge i_clk) begin : control_register
        if (config_in_reset) begin
            control_enable <= 1'b0;
            soft_reset_reg <= 1'b0;
        end else begin
            soft_reset_reg <= 1'b0;
            if (register_write_pulse && register_write_index == REG_CTRL && register_write_strobe[0]) begin
                control_enable <= register_write_data[0];
                soft_reset_reg <= register_write_data[1];
            end
        end
    end

    // ---------------- State outputs: job ownership ----------------
    //! JOB_ID, NEURONS_USED, SYN_USED: network JOB_ASSIGN wins over a
    //! simultaneous local software write
    always_ff @(posedge i_clk) begin : job_ownership_registers
        if (config_in_reset) begin
            assigned_job_id <= '0;
            neurons_used    <= '0;
            synapses_used   <= '0;
        end else if (i_job_assign_write) begin
            assigned_job_id <= i_job_assign_job_id;
            neurons_used    <= i_job_assign_neurons_used;
            synapses_used   <= i_job_assign_synapses_used;
        end else if (register_write_pulse) begin
            case (register_write_index)
                REG_JOB_ID:       assigned_job_id <= apply_byte_strobes(assigned_job_id, register_write_data,
                                                                        register_write_strobe);
                REG_NEURONS_USED: neurons_used    <= apply_byte_strobes(neurons_used, register_write_data,
                                                                        register_write_strobe);
                REG_SYN_USED:     synapses_used   <= apply_byte_strobes(synapses_used, register_write_data,
                                                                        register_write_strobe);
                default: ;
            endcase
        end
    end

    // ---------------- State outputs: memory threshold + scratch ----------------
    //! MEM_THRESH and SCRATCH software registers
    always_ff @(posedge i_clk) begin : threshold_and_scratch_registers
        if (config_in_reset) begin
            fill_threshold_percent <= 8'd70;
            scratch                <= '0;
        end else if (register_write_pulse) begin
            case (register_write_index)
                REG_MEM_THRESH: if (register_write_strobe[0]) fill_threshold_percent <= register_write_data[7:0];
                REG_SCRATCH:    scratch <= apply_byte_strobes(scratch, register_write_data, register_write_strobe);
                default: ;
            endcase
        end
    end

    // ---------------- State outputs: watchdog supervisor ----------------
    //! WDOG_EVENTS (sticky, W1C), WDOG_COUNT (saturating), WDOG_IRQ_EN
    always_ff @(posedge i_clk) begin : watchdog_supervisor
        if (config_in_reset) begin
            watchdog_events      <= '0;
            watchdog_event_count <= '0;
            watchdog_irq_enable  <= '0;
        end else begin
            watchdog_events <= watchdog_events_cleared | 32'(i_watchdog_event_pulses);
            if (watchdog_events_this_cycle != 0)
                watchdog_event_count <= (watchdog_event_count > 32'hFFFF_FFE0) ? 32'hFFFF_FFFF
                                        : watchdog_event_count + 32'(watchdog_events_this_cycle);
            if (register_write_pulse && register_write_index == REG_WDOG_IRQ_EN)
                watchdog_irq_enable <= apply_byte_strobes(watchdog_irq_enable, register_write_data,
                                                          register_write_strobe);
        end
    end

    // ---------------- State outputs: register read mux ----------------
    //! Read data for the AXI4-Lite slave (combinational, captured on AR)
    always_comb begin : register_read_mux
        case (register_read_index)
            REG_MAGIC:        register_read_data = MAGIC_VALUE;
            REG_CHAIN_LAYOUT: register_read_data = {16'd0, i_side_b_count, i_side_a_count};
            REG_VERSION:      register_read_data = VERSION_VALUE;
            REG_NEURON_CAP:   register_read_data = NEURON_CAPACITY;
            REG_SYNAPSE_CAP:  register_read_data = SYNAPSE_CAPACITY;
            REG_BRAM_KB:      register_read_data = BRAM_SIZE_KIB;
            REG_DDR_MB:       register_read_data = DDR_SIZE_MIB;
            REG_NODE_CFG:     register_read_data = node_config;
            REG_CTRL:         register_read_data = {31'd0, control_enable};
            REG_JOB_ID:       register_read_data = assigned_job_id;
            REG_NEURONS_USED: register_read_data = neurons_used;
            REG_SYN_USED:     register_read_data = synapses_used;
            REG_MEM_THRESH:   register_read_data = {24'd0, fill_threshold_percent};
            REG_STATUS:       register_read_data = {25'd0, (watchdog_events != 0), control_enable,
                                                    node_config[16], node_config[17],
                                                    synapses_over_threshold_reg, i_core_mid_timestep, node_busy};
            REG_NEURONS_FREE: register_read_data = neurons_free_value;
            REG_TIMESTEP:     register_read_data = i_core_timestep;
            REG_SCRATCH:      register_read_data = scratch;
            REG_LINK_UP:      register_read_data = 32'(i_link_up);
            REG_NUM_LINKS:    register_read_data = 32'(NUM_LINKS);
            REG_WDOG_EVENTS:  register_read_data = watchdog_events;
            REG_WDOG_COUNT:   register_read_data = watchdog_event_count;
            REG_WDOG_IRQ_EN:  register_read_data = watchdog_irq_enable;
            default:          register_read_data = '0;
        endcase
    end

    // ---------------- Outputs ----------------
    //! Output registers: over-threshold flag (also STATUS[2]), busy,
    //! neurons_free and irq, each one cycle after its sources
    always_ff @(posedge i_clk) begin : output_registers
        if (config_in_reset) begin
            synapses_over_threshold_reg <= 1'b0;
            busy_reg                    <= 1'b0;
            neurons_free_reg            <= NEURON_CAPACITY;
            irq_reg                     <= 1'b0;
        end else begin
            synapses_over_threshold_reg <= (synapses_used_times_100 >= synapse_threshold_product) &&
                                           (synapses_used != '0);
            busy_reg                    <= node_busy;
            neurons_free_reg            <= neurons_free_value;
            irq_reg                     <= |(watchdog_events & watchdog_irq_enable);
        end
    end

    // ---------------- Final assigns ----------------
    assign o_node_id                 = node_config[7:0];     // flip-flops
    assign o_num_nodes               = node_config[15:8];
    assign o_is_master               = node_config[16];
    assign o_id_valid                = node_config[17];
    assign o_node_enable             = control_enable;
    assign o_soft_reset_pulse        = soft_reset_reg;
    assign o_busy                    = busy_reg;
    assign o_job_id                  = assigned_job_id;
    assign o_neurons_free            = neurons_free_reg;
    assign o_synapses_over_threshold = synapses_over_threshold_reg;
    assign o_irq                     = irq_reg;
endmodule
