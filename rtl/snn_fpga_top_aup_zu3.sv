`timescale 1ns/1ps
//! snn_fpga_top_aup_zu3 - complete PL design of one AUP-ZU3 board: fabric node + neuron core.
//!
//!   Pmod JA / JB <-> snn_node_top_aup_zu3 (links, router, controller, barrier, config regs)
//!                         | core_in / core_out / tick / weight write port
//!                    snn_neuron_core (event-driven LIF neurons, weights in block RAM)
//!
//! This is the module the Vivado block design instantiates (next to the Zynq PS,
//! the AXI DMA and the MMCM); every board runs the same bitstream, only IS_MASTER
//! differs. Ports are the board-level ones of snn_node_top_aup_zu3 minus the core
//! interface, which is internal here.
//!
//! Sizing (XCZU3EG, 216 BRAM36): WEIGHT_DEPTH 262144 x 16 bit = 128 BRAM36,
//! MAX_NEURONS 1024 -> ~10 BRAM36 of neuron state, spike lists and input buffer.
//! NEURON_CAPACITY / SYNAPSE_CAPACITY reported to the allocator follow the core.
//! Generated from snn_node_top_aup_zu3's port list (scratchpad gen_fpga_top.py); keep in sync.
module snn_fpga_top_aup_zu3 import snn_pkg::*; #(
    parameter bit IS_MASTER          = 1'b0,                   //! 1 = master FPGA (enumerates, barrier, host DMA)
    parameter int MAX_NEURONS        = 1024,                   //! neurons the core hosts (power of 2)
    parameter int WEIGHT_DEPTH       = 262144,                 //! 16-bit weights the core stores (power of 2)
    parameter int PROJECTION_COUNT   = 4,                      //! core projection table entries
    parameter int INPUT_BUFFER_BEATS = 512                     //! core input buffer, beats
)(
    input  logic        i_rst,                        //! reset level, any clock domain, active high (synchronised into every domain)
    input  logic        i_sys_clk,                    //! system clock
    input  logic        i_link_clk,                   //! Pmod link clock, 50 MHz (MMCM from the PL 100 MHz clock)

    // Pmod pins
    input  logic [7:0]  i_pmod_a_pin_in,              //! Pmod JA (link A) pad inputs
    output logic [7:0]  o_pmod_a_pin_out,             //! Pmod JA pad output values
    output logic [7:0]  o_pmod_a_pin_output_enable,   //! Pmod JA pad output enables
    input  logic [7:0]  i_pmod_b_pin_in,              //! Pmod JB (link B) pad inputs
    output logic [7:0]  o_pmod_b_pin_out,             //! Pmod JB pad output values
    output logic [7:0]  o_pmod_b_pin_output_enable,   //! Pmod JB pad output enables
    input  logic [1:0]  i_link_role_swap,             //! {B, A}: swap the Pmod row roles (slide switches; 0 for JB -> JA cabling)
    output logic [7:0]  o_link_status,                //! per link {role_conflict, driving, rx_locked, channel_up}: [3:0] A, [7:4] B

    // AXI-Lite: node config / status registers
    input  logic [7:0]  i_s_axi_cfg_awaddr,           //! config regs: write byte address
    input  logic        i_s_axi_cfg_awvalid,          //! config regs: write address valid
    output logic        o_s_axi_cfg_awready,          //! config regs: write address ready
    input  logic [31:0] i_s_axi_cfg_wdata,            //! config regs: write data
    input  logic [3:0]  i_s_axi_cfg_wstrb,            //! config regs: write byte strobes
    input  logic        i_s_axi_cfg_wvalid,           //! config regs: write data valid
    output logic        o_s_axi_cfg_wready,           //! config regs: write data ready
    output logic [1:0]  o_s_axi_cfg_bresp,            //! config regs: write response
    output logic        o_s_axi_cfg_bvalid,           //! config regs: write response valid
    input  logic        i_s_axi_cfg_bready,           //! config regs: write response ready
    input  logic [7:0]  i_s_axi_cfg_araddr,           //! config regs: read byte address
    input  logic        i_s_axi_cfg_arvalid,          //! config regs: read address valid
    output logic        o_s_axi_cfg_arready,          //! config regs: read address ready
    output logic [31:0] o_s_axi_cfg_rdata,            //! config regs: read data
    output logic [1:0]  o_s_axi_cfg_rresp,            //! config regs: read response
    output logic        o_s_axi_cfg_rvalid,           //! config regs: read data valid
    input  logic        i_s_axi_cfg_rready,           //! config regs: read data ready

    // AXI-Lite: barrier (master only; tied off on daughters)
    input  logic [7:0]  i_s_axi_bar_awaddr,           //! barrier: write byte address
    input  logic        i_s_axi_bar_awvalid,          //! barrier: write address valid
    output logic        o_s_axi_bar_awready,          //! barrier: write address ready
    input  logic [31:0] i_s_axi_bar_wdata,            //! barrier: write data
    input  logic [3:0]  i_s_axi_bar_wstrb,            //! barrier: write byte strobes
    input  logic        i_s_axi_bar_wvalid,           //! barrier: write data valid
    output logic        o_s_axi_bar_wready,           //! barrier: write data ready
    output logic [1:0]  o_s_axi_bar_bresp,            //! barrier: write response
    output logic        o_s_axi_bar_bvalid,           //! barrier: write response valid
    input  logic        i_s_axi_bar_bready,           //! barrier: write response ready
    input  logic [7:0]  i_s_axi_bar_araddr,           //! barrier: read byte address
    input  logic        i_s_axi_bar_arvalid,          //! barrier: read address valid
    output logic        o_s_axi_bar_arready,          //! barrier: read address ready
    output logic [31:0] o_s_axi_bar_rdata,            //! barrier: read data
    output logic [1:0]  o_s_axi_bar_rresp,            //! barrier: read response
    output logic        o_s_axi_bar_rvalid,           //! barrier: read data valid
    input  logic        i_s_axi_bar_rready,           //! barrier: read data ready
    output logic        o_irq,                        //! interrupt: barrier events | watchdog events

    // host DMA streams (master only)
    input  logic [63:0] i_host_in_tdata,              //! host -> network: beat data
    input  logic        i_host_in_tlast,              //! host -> network: last beat
    input  logic        i_host_in_tvalid,             //! host -> network: beat valid
    output logic        o_host_in_tready,             //! host -> network: beat accepted
    output logic [63:0] o_host_out_tdata,             //! network -> host: beat data (PKT_OUT frames)
    output logic        o_host_out_tlast,             //! network -> host: last beat
    output logic        o_host_out_tuser,             //! network -> host: 1 on the last beat = aborted, discard
    output logic        o_host_out_tvalid,            //! network -> host: beat valid
    input  logic        i_host_out_tready,            //! network -> host: host takes the beat

    // control
    input  logic        i_enumeration_start,          //! master: force a (re-)enumeration

    // status
    output logic [7:0]  o_node_id,                    //! this FPGA's chain ID
    output logic [7:0]  o_num_nodes,                  //! number of FPGAs in the chain
    output logic        o_enumeration_done,           //! enumeration complete
    output logic [1:0]  o_link_up,                    //! link status: [0] = link A, [1] = link B (sys_clk)
    output logic [15:0] o_route_dropped_frame_count,  //! router: frames with no deliverable output (saturating)
    output logic [15:0] o_watchdog_event_pulses,      //! live watchdog event pulses, WDOG_EVENTS bit map (debug / ILA)

    // neuron core status
    output logic [15:0] o_core_dropped_frame_count,   //! core: aborted / non-spike input frames dropped (wraps)
    output logic        o_core_send_watchdog_pulse,   //! core: core_out stalled for a long time (debug / ILA)
    output logic        o_core_config_error           //! core: a spike hit a projection that does not fit (sticky)
);
    // ---------------- Signals ----------------
    logic [63:0] core_in_tdata;        //! node -> core: spike frame beat
    logic        core_in_tlast;        //! node -> core: last beat
    logic        core_in_tuser;        //! node -> core: aborted frame
    logic        core_in_tvalid;       //! node -> core: beat valid
    logic        core_in_tready;       //! node -> core: core takes the beat
    logic [63:0] core_out_tdata;       //! core -> node: frame beat
    logic        core_out_tlast;       //! core -> node: last beat
    logic        core_out_tvalid;      //! core -> node: beat valid
    logic        core_out_tready;      //! core -> node: beat accepted
    logic        core_tick_pulse;      //! start a timestep
    logic [31:0] core_tick_timestep;   //! timestep to compute
    logic        core_tick_done;       //! timestep finished
    logic [31:0] core_timestep;        //! core's current timestep
    logic        weight_write_valid;   //! PKT_WR write valid
    logic [63:0] weight_write_addr;    //! PKT_WR byte address
    logic [63:0] weight_write_data;    //! PKT_WR data
    logic        weight_write_ready;   //! core accepts the write
    logic        weight_memory_idle;   //! every write has taken effect

    // ---------------- Fabric node ----------------
    snn_node_top_aup_zu3 #(
        .IS_MASTER        (IS_MASTER),
        .NEURON_CAPACITY  (32'(MAX_NEURONS)),
        .SYNAPSE_CAPACITY (32'(WEIGHT_DEPTH))
    ) u_node (
        .i_rst                       (i_rst),
        .i_sys_clk                   (i_sys_clk),
        .i_link_clk                  (i_link_clk),
        .i_pmod_a_pin_in             (i_pmod_a_pin_in),
        .o_pmod_a_pin_out            (o_pmod_a_pin_out),
        .o_pmod_a_pin_output_enable  (o_pmod_a_pin_output_enable),
        .i_pmod_b_pin_in             (i_pmod_b_pin_in),
        .o_pmod_b_pin_out            (o_pmod_b_pin_out),
        .o_pmod_b_pin_output_enable  (o_pmod_b_pin_output_enable),
        .i_link_role_swap            (i_link_role_swap),
        .o_link_status               (o_link_status),
        .i_s_axi_cfg_awaddr          (i_s_axi_cfg_awaddr),
        .i_s_axi_cfg_awvalid         (i_s_axi_cfg_awvalid),
        .o_s_axi_cfg_awready         (o_s_axi_cfg_awready),
        .i_s_axi_cfg_wdata           (i_s_axi_cfg_wdata),
        .i_s_axi_cfg_wstrb           (i_s_axi_cfg_wstrb),
        .i_s_axi_cfg_wvalid          (i_s_axi_cfg_wvalid),
        .o_s_axi_cfg_wready          (o_s_axi_cfg_wready),
        .o_s_axi_cfg_bresp           (o_s_axi_cfg_bresp),
        .o_s_axi_cfg_bvalid          (o_s_axi_cfg_bvalid),
        .i_s_axi_cfg_bready          (i_s_axi_cfg_bready),
        .i_s_axi_cfg_araddr          (i_s_axi_cfg_araddr),
        .i_s_axi_cfg_arvalid         (i_s_axi_cfg_arvalid),
        .o_s_axi_cfg_arready         (o_s_axi_cfg_arready),
        .o_s_axi_cfg_rdata           (o_s_axi_cfg_rdata),
        .o_s_axi_cfg_rresp           (o_s_axi_cfg_rresp),
        .o_s_axi_cfg_rvalid          (o_s_axi_cfg_rvalid),
        .i_s_axi_cfg_rready          (i_s_axi_cfg_rready),
        .i_s_axi_bar_awaddr          (i_s_axi_bar_awaddr),
        .i_s_axi_bar_awvalid         (i_s_axi_bar_awvalid),
        .o_s_axi_bar_awready         (o_s_axi_bar_awready),
        .i_s_axi_bar_wdata           (i_s_axi_bar_wdata),
        .i_s_axi_bar_wstrb           (i_s_axi_bar_wstrb),
        .i_s_axi_bar_wvalid          (i_s_axi_bar_wvalid),
        .o_s_axi_bar_wready          (o_s_axi_bar_wready),
        .o_s_axi_bar_bresp           (o_s_axi_bar_bresp),
        .o_s_axi_bar_bvalid          (o_s_axi_bar_bvalid),
        .i_s_axi_bar_bready          (i_s_axi_bar_bready),
        .i_s_axi_bar_araddr          (i_s_axi_bar_araddr),
        .i_s_axi_bar_arvalid         (i_s_axi_bar_arvalid),
        .o_s_axi_bar_arready         (o_s_axi_bar_arready),
        .o_s_axi_bar_rdata           (o_s_axi_bar_rdata),
        .o_s_axi_bar_rresp           (o_s_axi_bar_rresp),
        .o_s_axi_bar_rvalid          (o_s_axi_bar_rvalid),
        .i_s_axi_bar_rready          (i_s_axi_bar_rready),
        .o_irq                       (o_irq),
        .i_host_in_tdata             (i_host_in_tdata),
        .i_host_in_tlast             (i_host_in_tlast),
        .i_host_in_tvalid            (i_host_in_tvalid),
        .o_host_in_tready            (o_host_in_tready),
        .o_host_out_tdata            (o_host_out_tdata),
        .o_host_out_tlast            (o_host_out_tlast),
        .o_host_out_tuser            (o_host_out_tuser),
        .o_host_out_tvalid           (o_host_out_tvalid),
        .i_host_out_tready           (i_host_out_tready),
        .i_enumeration_start         (i_enumeration_start),
        .o_node_id                   (o_node_id),
        .o_num_nodes                 (o_num_nodes),
        .o_enumeration_done          (o_enumeration_done),
        .o_link_up                   (o_link_up),
        .o_route_dropped_frame_count (o_route_dropped_frame_count),
        .o_watchdog_event_pulses     (o_watchdog_event_pulses),
        .o_core_in_tdata             (core_in_tdata),
        .o_core_in_tlast             (core_in_tlast),
        .o_core_in_tuser             (core_in_tuser),
        .o_core_in_tvalid            (core_in_tvalid),
        .i_core_in_tready            (core_in_tready),
        .i_core_out_tdata            (core_out_tdata),
        .i_core_out_tlast            (core_out_tlast),
        .i_core_out_tvalid           (core_out_tvalid),
        .o_core_out_tready           (core_out_tready),
        .o_core_tick_pulse           (core_tick_pulse),
        .o_core_tick_timestep        (core_tick_timestep),
        .i_core_tick_done            (core_tick_done),
        .i_core_timestep             (core_timestep),
        .o_weight_write_valid        (weight_write_valid),
        .o_weight_write_addr         (weight_write_addr),
        .o_weight_write_data         (weight_write_data),
        .i_weight_write_ready        (weight_write_ready),
        .i_weight_memory_idle        (weight_memory_idle)
    );

    // ---------------- Neuron core ----------------
    snn_neuron_core #(
        .MAX_NEURONS        (MAX_NEURONS),
        .WEIGHT_DEPTH       (WEIGHT_DEPTH),
        .PROJECTION_COUNT   (PROJECTION_COUNT),
        .INPUT_BUFFER_BEATS (INPUT_BUFFER_BEATS)
    ) u_core (
        .i_clk                 (i_sys_clk),
        .i_rst                 (i_rst),
        .i_node_id             (o_node_id),
        .i_core_in_tdata       (core_in_tdata),
        .i_core_in_tlast       (core_in_tlast),
        .i_core_in_tuser       (core_in_tuser),
        .i_core_in_tvalid      (core_in_tvalid),
        .o_core_in_tready      (core_in_tready),
        .o_core_out_tdata      (core_out_tdata),
        .o_core_out_tlast      (core_out_tlast),
        .o_core_out_tvalid     (core_out_tvalid),
        .i_core_out_tready     (core_out_tready),
        .i_core_tick_pulse     (core_tick_pulse),
        .i_core_tick_timestep  (core_tick_timestep),
        .o_core_tick_done      (core_tick_done),
        .o_core_timestep       (core_timestep),
        .i_weight_write_valid  (weight_write_valid),
        .i_weight_write_addr   (weight_write_addr),
        .i_weight_write_data   (weight_write_data),
        .o_weight_write_ready  (weight_write_ready),
        .o_weight_memory_idle  (weight_memory_idle),
        .o_dropped_frame_count (o_core_dropped_frame_count),
        .o_send_watchdog_pulse (o_core_send_watchdog_pulse),
        .o_config_error        (o_core_config_error)
    );
endmodule
