`timescale 1ns/1ps
//! snn_node_top_aup_zu3 - snn_node_top for the RealDigital AUP-ZU3 (XCZU3EG).
//!
//! The XCZU3EG has no PL transceivers, so the two chain links run
//! "Aurora over Pmod": snn_pmod_link_phy (64B/66B blocks on 3 data wires + a
//! forwarded clock each way) behind the unchanged snn_link_bridge.
//!
//!      Pmod JA (8 pins) = link A               Pmod JB (8 pins) = link B
//!        snn_pmod_pin_interface (role 1^swap)    snn_pmod_pin_interface (role 0^swap)
//!        snn_pmod_link_phy                       snn_pmod_link_phy
//!                \                                /
//!                 +-------- snn_node_top --------+   (everything else unchanged)
//!
//! Cabling: a straight 2x6 Pmod cable from this board's JB to the next
//! board's JA. Any other pairing (JA-JA, JB-JB) needs link_role_swap set on
//! one end; a wrong setting is safe (nothing drives, the link stays down and
//! link_status shows it).
//! Do NOT connect the cable's VCC wires between boards, only GND + signals.
//!
//! Speed at link_clk = 50 MHz: 3 lanes x 50 Mb/s = 150 Mb/s raw per
//! direction, ~17 MB/s of 64-bit beats after 64B/66B + frame overhead.
//!
//! Top level (block design wrapper) for each Pmod pin n:
//!     assign ja[n] = pmod_a_pin_output_enable[n] ? pmod_a_pin_out[n] : 1'bz;
//!     assign pmod_a_pin_in[n] = ja[n];
//! Pins, pull-downs and clocks: constraints/aup_zu3_pmod.xdc
//!
//! The Pmod PHY watchdogs (alive / training timeout) appear in WDOG_EVENTS
//! bits 9 (link A) and 10 (link B); see snn_node_top.
module snn_node_top_aup_zu3 import snn_pkg::*; #(
    parameter bit          IS_MASTER                     = 1'b0,         //! 1 = master FPGA (enumerates, barrier, host DMA)
    parameter logic [31:0] NEURON_CAPACITY               = 32'd1024,     //! neurons this bitstream can host
    parameter logic [31:0] SYNAPSE_CAPACITY              = 32'd1048576,  //! weights this node can store
    parameter logic [31:0] BRAM_SIZE_KIB                 = 32'd972,      //! on-chip RAM for the core, KiB (XCZU3EG: 216 x 36Kb)
    parameter logic [31:0] DDR_SIZE_MIB                  = 32'd0,        //! external DDR for the core, MiB
    parameter int          LINK_FIFO_ADDR_WIDTH          = 9,            //! log2 of each link bridge's TX / RX FIFO depth (beats)
    parameter int          AUTO_ENUMERATION_DELAY_CYCLES = 1000,         //! master: sys_clk cycles a link must be up before enumeration starts
    parameter int          ROUTER_WATCHDOG_CYCLES        = 4096,         //! router: sys_clk cycles an input may starve mid-frame
    parameter int          CONTROLLER_WATCHDOG_CYCLES    = 8192,         //! node controller RX / TX stream watchdog, sys_clk cycles
    parameter int          LINK_WATCHDOG_CYCLES          = 1 << 20,      //! link bridges: link_clk cycles without progress before a link reset
    parameter int          TICK_WATCHDOG_CYCLES          = 1 << 22,      //! node controller: sys_clk cycles the core may take for one timestep
    parameter int          ENUMERATION_WATCHDOG_CYCLES   = 1 << 18,      //! master: sys_clk cycles to wait for ENUM_DONE before retrying
    parameter int          PHY_ALIVE_TIMEOUT_CYCLES      = 1024,         //! Pmod PHY: link_clk cycles without a received block -> link down
    parameter int          PHY_TRAINING_TIMEOUT_CYCLES   = 1 << 16       //! Pmod PHY: link_clk cycles stuck training -> retrain
)(
    // ---------------- I/O ----------------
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

    // neuron core
    output logic [63:0] o_core_in_tdata,              //! spike frames to the core: beat data
    output logic        o_core_in_tlast,              //! spike frames to the core: last beat
    output logic        o_core_in_tuser,              //! spike frames to the core: 1 on the last beat = aborted, discard
    output logic        o_core_in_tvalid,             //! spike frames to the core: beat valid
    input  logic        i_core_in_tready,             //! spike frames to the core: core takes the beat
    input  logic [63:0] i_core_out_tdata,             //! frames from the core: beat data
    input  logic        i_core_out_tlast,             //! frames from the core: last beat
    input  logic        i_core_out_tvalid,            //! frames from the core: beat valid
    output logic        o_core_out_tready,            //! frames from the core: beat accepted
    output logic        o_core_tick_pulse,            //! 1-cycle pulse: start timestep core_tick_timestep
    output logic [31:0] o_core_tick_timestep,         //! timestep the core must compute
    input  logic        i_core_tick_done,             //! core finished the timestep
    input  logic [31:0] i_core_timestep,              //! core's current timestep (status register)

    // weight memory write port
    output logic        o_weight_write_valid,         //! weight write valid
    output logic [63:0] o_weight_write_addr,          //! weight write byte address
    output logic [63:0] o_weight_write_data,          //! weight write data
    input  logic        i_weight_write_ready,         //! memory accepts the write
    input  logic        i_weight_memory_idle,         //! all accepted writes have landed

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
    output logic [15:0] o_watchdog_event_pulses       //! live watchdog event pulses, WDOG_EVENTS bit map (debug / ILA)
);
    // ---------------- Signals ----------------
    // link A: Aurora framing interface between snn_node_top and the PHY
    logic [63:0] link_a_tx_tdata;                   //! node -> PHY A: beat data
    logic [7:0]  link_a_tx_tkeep;                   //! node -> PHY A: byte keep
    logic        link_a_tx_tlast;                   //! node -> PHY A: last beat
    logic        link_a_tx_tvalid;                  //! node -> PHY A: beat valid
    logic        link_a_tx_tready;                  //! node -> PHY A: PHY takes the beat
    logic [63:0] link_a_rx_tdata;                   //! PHY A -> node: beat data
    logic [7:0]  link_a_rx_tkeep;                   //! PHY A -> node: byte keep
    logic        link_a_rx_tlast;                   //! PHY A -> node: last beat
    logic        link_a_rx_tvalid;                  //! PHY A -> node: beat valid
    logic        link_a_channel_up;                 //! PHY A channel up
    logic        link_a_reset_request;              //! node -> PHY A: retrain request
    // link B: Aurora framing interface between snn_node_top and the PHY
    logic [63:0] link_b_tx_tdata;                   //! node -> PHY B: beat data
    logic [7:0]  link_b_tx_tkeep;                   //! node -> PHY B: byte keep
    logic        link_b_tx_tlast;                   //! node -> PHY B: last beat
    logic        link_b_tx_tvalid;                  //! node -> PHY B: beat valid
    logic        link_b_tx_tready;                  //! node -> PHY B: PHY takes the beat
    logic [63:0] link_b_rx_tdata;                   //! PHY B -> node: beat data
    logic [7:0]  link_b_rx_tkeep;                   //! PHY B -> node: byte keep
    logic        link_b_rx_tlast;                   //! PHY B -> node: last beat
    logic        link_b_rx_tvalid;                  //! PHY B -> node: beat valid
    logic        link_b_channel_up;                 //! PHY B channel up
    logic        link_b_reset_request;              //! node -> PHY B: retrain request

    // PHY <-> pin interface
    logic [2:0]  link_a_pin_tx_data;                //! PHY A TX data lanes
    logic [2:0]  link_a_pin_rx_data;                //! PHY A RX data lanes (listen row)
    logic        link_a_pin_rx_clk;                 //! PHY A forwarded receive clock
    logic [2:0]  link_b_pin_tx_data;                //! PHY B TX data lanes
    logic [2:0]  link_b_pin_rx_data;                //! PHY B RX data lanes (listen row)
    logic        link_b_pin_rx_clk;                 //! PHY B forwarded receive clock

    // status
    logic        link_a_driving;                    //! Pmod JA drive row enabled
    logic        link_b_driving;                    //! Pmod JB drive row enabled
    logic        link_a_role_conflict;              //! Pmod JA drive row driven by someone else
    logic        link_b_role_conflict;              //! Pmod JB drive row driven by someone else
    logic        link_a_rx_locked;                  //! PHY A receiver has block lock
    logic        link_b_rx_locked;                  //! PHY B receiver has block lock

    // link_clk domain reset FSM
    typedef enum logic {LINK_DOMAIN_RESET, LINK_DOMAIN_RUN} link_domain_state_e;   //! link_clk domain FSM states
    (* fsm_safe_state = "reset_state" *)
    link_domain_state_e link_domain_state = LINK_DOMAIN_RESET;   //! link_clk domain FSM current state
    link_domain_state_e link_domain_next_state;     //! link_clk domain FSM next state (combinational)
    logic        link_rst;                          //! rst synchronised into link_clk
    logic        link_domain_in_reset;              //! link_clk domain FSM is in LINK_DOMAIN_RESET

    // PHY watchdogs
    logic        link_a_phy_watchdog_pulse;         //! PHY A watchdog expired (link_clk pulse)
    logic        link_b_phy_watchdog_pulse;         //! PHY B watchdog expired (link_clk pulse)
    logic        link_a_phy_watchdog_toggle;        //! PHY A watchdog event toggle (to the sys_clk supervisor)
    logic        link_b_phy_watchdog_toggle;        //! PHY B watchdog event toggle (to the sys_clk supervisor)

    // ---------------- Reset synchroniser ----------------
    snn_reset_synchroniser u_link_reset_synchroniser (  //! rst into link_clk (for this module's own link_clk registers)
        .i_clk(i_link_clk), .i_rst_in(i_rst), .o_rst_out(link_rst)
    );

    // ---------------- Assigns ----------------
    assign link_domain_in_reset = (link_domain_state == LINK_DOMAIN_RESET);

    // ---------------- FSM: link_clk domain ----------------
    //! Next-state logic: stay by default; reset has priority, then the transitions
    always_comb begin : link_domain_next_state_logic
        link_domain_next_state = link_domain_state;
        if (link_rst) link_domain_next_state = LINK_DOMAIN_RESET;
        else case (link_domain_state)
            LINK_DOMAIN_RESET: link_domain_next_state = LINK_DOMAIN_RUN;
            LINK_DOMAIN_RUN:   link_domain_next_state = LINK_DOMAIN_RUN;
            default:           link_domain_next_state = LINK_DOMAIN_RESET;   // self-healing
        endcase
    end

    //! link_clk domain state register
    always_ff @(posedge i_link_clk) begin : link_domain_state_register
        link_domain_state <= link_domain_next_state;
    end

    // ---------------- State outputs: PHY watchdog toggles ----------------
    //! PHY watchdog pulses -> toggles, so the sys_clk supervisor can sample them; cleared in LINK_DOMAIN_RESET
    always_ff @(posedge i_link_clk) begin : phy_watchdog_toggles
        if (link_domain_in_reset) begin
            link_a_phy_watchdog_toggle <= 1'b0;
            link_b_phy_watchdog_toggle <= 1'b0;
        end else begin
            link_a_phy_watchdog_toggle <= link_a_phy_watchdog_toggle ^ link_a_phy_watchdog_pulse;
            link_b_phy_watchdog_toggle <= link_b_phy_watchdog_toggle ^ link_b_phy_watchdog_pulse;
        end
    end

    // ---------------- Link A: Pmod JA ----------------
    snn_pmod_pin_interface u_link_a_pins (
        .i_rst               (i_rst),
        .i_user_clk          (i_link_clk),
        .i_role              (1'b1 ^ i_link_role_swap[0]),
        .i_phy_tx_data       (link_a_pin_tx_data),
        .o_phy_rx_clk        (link_a_pin_rx_clk),
        .o_phy_rx_data       (link_a_pin_rx_data),
        .i_pin_in            (i_pmod_a_pin_in),
        .o_pin_out           (o_pmod_a_pin_out),
        .o_pin_output_enable (o_pmod_a_pin_output_enable),
        .o_driving           (link_a_driving),
        .o_role_conflict     (link_a_role_conflict)
    );

    snn_pmod_link_phy #(
        .ALIVE_TIMEOUT_CYCLES    (PHY_ALIVE_TIMEOUT_CYCLES),
        .TRAINING_TIMEOUT_CYCLES (PHY_TRAINING_TIMEOUT_CYCLES)
    ) u_link_a_phy (
        .i_rst                    (i_rst),
        .i_user_clk               (i_link_clk),
        .i_link_reset             (link_a_reset_request),
        .o_channel_up             (link_a_channel_up),
        .i_tx_tdata               (link_a_tx_tdata),
        .i_tx_tkeep               (link_a_tx_tkeep),
        .i_tx_tlast               (link_a_tx_tlast),
        .i_tx_tvalid              (link_a_tx_tvalid),
        .o_tx_tready              (link_a_tx_tready),
        .o_rx_tdata               (link_a_rx_tdata),
        .o_rx_tkeep               (link_a_rx_tkeep),
        .o_rx_tlast               (link_a_rx_tlast),
        .o_rx_tvalid              (link_a_rx_tvalid),
        .o_pin_tx_data            (link_a_pin_tx_data),
        .i_pin_rx_clk             (link_a_pin_rx_clk),
        .i_pin_rx_data            (link_a_pin_rx_data),
        .o_status_rx_locked       (link_a_rx_locked),
        .o_status_peer_link       (),
        .o_crc_error_count        (),
        .o_block_error_count      (),
        .o_retrain_count          (),
        .o_watchdog_expired_pulse (link_a_phy_watchdog_pulse)
    );

    // ---------------- Link B: Pmod JB ----------------
    snn_pmod_pin_interface u_link_b_pins (
        .i_rst               (i_rst),
        .i_user_clk          (i_link_clk),
        .i_role              (1'b0 ^ i_link_role_swap[1]),
        .i_phy_tx_data       (link_b_pin_tx_data),
        .o_phy_rx_clk        (link_b_pin_rx_clk),
        .o_phy_rx_data       (link_b_pin_rx_data),
        .i_pin_in            (i_pmod_b_pin_in),
        .o_pin_out           (o_pmod_b_pin_out),
        .o_pin_output_enable (o_pmod_b_pin_output_enable),
        .o_driving           (link_b_driving),
        .o_role_conflict     (link_b_role_conflict)
    );

    snn_pmod_link_phy #(
        .ALIVE_TIMEOUT_CYCLES    (PHY_ALIVE_TIMEOUT_CYCLES),
        .TRAINING_TIMEOUT_CYCLES (PHY_TRAINING_TIMEOUT_CYCLES)
    ) u_link_b_phy (
        .i_rst                    (i_rst),
        .i_user_clk               (i_link_clk),
        .i_link_reset             (link_b_reset_request),
        .o_channel_up             (link_b_channel_up),
        .i_tx_tdata               (link_b_tx_tdata),
        .i_tx_tkeep               (link_b_tx_tkeep),
        .i_tx_tlast               (link_b_tx_tlast),
        .i_tx_tvalid              (link_b_tx_tvalid),
        .o_tx_tready              (link_b_tx_tready),
        .o_rx_tdata               (link_b_rx_tdata),
        .o_rx_tkeep               (link_b_rx_tkeep),
        .o_rx_tlast               (link_b_rx_tlast),
        .o_rx_tvalid              (link_b_rx_tvalid),
        .o_pin_tx_data            (link_b_pin_tx_data),
        .i_pin_rx_clk             (link_b_pin_rx_clk),
        .i_pin_rx_data            (link_b_pin_rx_data),
        .o_status_rx_locked       (link_b_rx_locked),
        .o_status_peer_link       (),
        .o_crc_error_count        (),
        .o_block_error_count      (),
        .o_retrain_count          (),
        .o_watchdog_expired_pulse (link_b_phy_watchdog_pulse)
    );

    // ---------------- The node (unchanged) ----------------
    snn_node_top #(
        .IS_MASTER                     (IS_MASTER),
        .NEURON_CAPACITY               (NEURON_CAPACITY),
        .SYNAPSE_CAPACITY              (SYNAPSE_CAPACITY),
        .BRAM_SIZE_KIB                 (BRAM_SIZE_KIB),
        .DDR_SIZE_MIB                  (DDR_SIZE_MIB),
        .LINK_FIFO_ADDR_WIDTH          (LINK_FIFO_ADDR_WIDTH),
        .AUTO_ENUMERATION_DELAY_CYCLES (AUTO_ENUMERATION_DELAY_CYCLES),
        .ROUTER_WATCHDOG_CYCLES        (ROUTER_WATCHDOG_CYCLES),
        .CONTROLLER_WATCHDOG_CYCLES    (CONTROLLER_WATCHDOG_CYCLES),
        .LINK_WATCHDOG_CYCLES          (LINK_WATCHDOG_CYCLES),
        .TICK_WATCHDOG_CYCLES          (TICK_WATCHDOG_CYCLES),
        .ENUMERATION_WATCHDOG_CYCLES   (ENUMERATION_WATCHDOG_CYCLES)
    ) u_node (
        .i_rst                      (i_rst),
        .i_sys_clk                  (i_sys_clk),
        .i_link_a_user_clk          (i_link_clk),
        .i_link_a_phy_channel_up    (link_a_channel_up),
        .o_link_a_phy_tx_tdata      (link_a_tx_tdata),
        .o_link_a_phy_tx_tkeep      (link_a_tx_tkeep),
        .o_link_a_phy_tx_tlast      (link_a_tx_tlast),
        .o_link_a_phy_tx_tvalid     (link_a_tx_tvalid),
        .i_link_a_phy_tx_tready     (link_a_tx_tready),
        .i_link_a_phy_rx_tdata      (link_a_rx_tdata),
        .i_link_a_phy_rx_tkeep      (link_a_rx_tkeep),
        .i_link_a_phy_rx_tlast      (link_a_rx_tlast),
        .i_link_a_phy_rx_tvalid     (link_a_rx_tvalid),
        .o_link_a_reset_request     (link_a_reset_request),
        .i_link_b_user_clk          (i_link_clk),
        .i_link_b_phy_channel_up    (link_b_channel_up),
        .o_link_b_phy_tx_tdata      (link_b_tx_tdata),
        .o_link_b_phy_tx_tkeep      (link_b_tx_tkeep),
        .o_link_b_phy_tx_tlast      (link_b_tx_tlast),
        .o_link_b_phy_tx_tvalid     (link_b_tx_tvalid),
        .i_link_b_phy_tx_tready     (link_b_tx_tready),
        .i_link_b_phy_rx_tdata      (link_b_rx_tdata),
        .i_link_b_phy_rx_tkeep      (link_b_rx_tkeep),
        .i_link_b_phy_rx_tlast      (link_b_rx_tlast),
        .i_link_b_phy_rx_tvalid     (link_b_rx_tvalid),
        .o_link_b_reset_request     (link_b_reset_request),
        .i_s_axi_cfg_awaddr         (i_s_axi_cfg_awaddr),
        .i_s_axi_cfg_awvalid        (i_s_axi_cfg_awvalid),
        .o_s_axi_cfg_awready        (o_s_axi_cfg_awready),
        .i_s_axi_cfg_wdata          (i_s_axi_cfg_wdata),
        .i_s_axi_cfg_wstrb          (i_s_axi_cfg_wstrb),
        .i_s_axi_cfg_wvalid         (i_s_axi_cfg_wvalid),
        .o_s_axi_cfg_wready         (o_s_axi_cfg_wready),
        .o_s_axi_cfg_bresp          (o_s_axi_cfg_bresp),
        .o_s_axi_cfg_bvalid         (o_s_axi_cfg_bvalid),
        .i_s_axi_cfg_bready         (i_s_axi_cfg_bready),
        .i_s_axi_cfg_araddr         (i_s_axi_cfg_araddr),
        .i_s_axi_cfg_arvalid        (i_s_axi_cfg_arvalid),
        .o_s_axi_cfg_arready        (o_s_axi_cfg_arready),
        .o_s_axi_cfg_rdata          (o_s_axi_cfg_rdata),
        .o_s_axi_cfg_rresp          (o_s_axi_cfg_rresp),
        .o_s_axi_cfg_rvalid         (o_s_axi_cfg_rvalid),
        .i_s_axi_cfg_rready         (i_s_axi_cfg_rready),
        .i_s_axi_bar_awaddr         (i_s_axi_bar_awaddr),
        .i_s_axi_bar_awvalid        (i_s_axi_bar_awvalid),
        .o_s_axi_bar_awready        (o_s_axi_bar_awready),
        .i_s_axi_bar_wdata          (i_s_axi_bar_wdata),
        .i_s_axi_bar_wstrb          (i_s_axi_bar_wstrb),
        .i_s_axi_bar_wvalid         (i_s_axi_bar_wvalid),
        .o_s_axi_bar_wready         (o_s_axi_bar_wready),
        .o_s_axi_bar_bresp          (o_s_axi_bar_bresp),
        .o_s_axi_bar_bvalid         (o_s_axi_bar_bvalid),
        .i_s_axi_bar_bready         (i_s_axi_bar_bready),
        .i_s_axi_bar_araddr         (i_s_axi_bar_araddr),
        .i_s_axi_bar_arvalid        (i_s_axi_bar_arvalid),
        .o_s_axi_bar_arready        (o_s_axi_bar_arready),
        .o_s_axi_bar_rdata          (o_s_axi_bar_rdata),
        .o_s_axi_bar_rresp          (o_s_axi_bar_rresp),
        .o_s_axi_bar_rvalid         (o_s_axi_bar_rvalid),
        .i_s_axi_bar_rready         (i_s_axi_bar_rready),
        .o_irq                      (o_irq),
        .o_core_in_tdata            (o_core_in_tdata),
        .o_core_in_tlast            (o_core_in_tlast),
        .o_core_in_tuser            (o_core_in_tuser),
        .o_core_in_tvalid           (o_core_in_tvalid),
        .i_core_in_tready           (i_core_in_tready),
        .i_core_out_tdata           (i_core_out_tdata),
        .i_core_out_tlast           (i_core_out_tlast),
        .i_core_out_tvalid          (i_core_out_tvalid),
        .o_core_out_tready          (o_core_out_tready),
        .o_core_tick_pulse          (o_core_tick_pulse),
        .o_core_tick_timestep       (o_core_tick_timestep),
        .i_core_tick_done           (i_core_tick_done),
        .i_core_timestep            (i_core_timestep),
        .o_weight_write_valid       (o_weight_write_valid),
        .o_weight_write_addr        (o_weight_write_addr),
        .o_weight_write_data        (o_weight_write_data),
        .i_weight_write_ready       (i_weight_write_ready),
        .i_weight_memory_idle       (i_weight_memory_idle),
        .i_host_in_tdata            (i_host_in_tdata),
        .i_host_in_tlast            (i_host_in_tlast),
        .i_host_in_tvalid           (i_host_in_tvalid),
        .o_host_in_tready           (o_host_in_tready),
        .o_host_out_tdata           (o_host_out_tdata),
        .o_host_out_tlast           (o_host_out_tlast),
        .o_host_out_tuser           (o_host_out_tuser),
        .o_host_out_tvalid          (o_host_out_tvalid),
        .i_host_out_tready          (i_host_out_tready),
        .i_enumeration_start        (i_enumeration_start),
        .o_node_id                  (o_node_id),
        .o_num_nodes                (o_num_nodes),
        .o_enumeration_done         (o_enumeration_done),
        .o_link_up                  (o_link_up),
        .o_route_dropped_frame_count(o_route_dropped_frame_count),
        .o_watchdog_event_pulses    (o_watchdog_event_pulses),
        .i_phy_watchdog_toggles     ({link_b_phy_watchdog_toggle, link_a_phy_watchdog_toggle})
    );

    // ---------------- Final assigns ----------------
    // Pure wiring of submodule status outputs (LEDs, no timing requirement)
    assign o_link_status = {link_b_role_conflict, link_b_driving, link_b_rx_locked, link_b_channel_up,
                          link_a_role_conflict, link_a_driving, link_a_rx_locked, link_a_channel_up};
endmodule
