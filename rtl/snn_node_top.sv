`timescale 1ns/1ps
//! snn_node_top - everything one FPGA needs to join the SNN chain.
//!
//!            PHY link A                        PHY link B
//!   (Aurora IP / Pmod PHY, user_clk)    (Aurora IP / Pmod PHY, user_clk)
//!                |  ^ link_a_reset_request        |  ^ link_b_reset_request
//!        snn_link_bridge (A)               snn_link_bridge (B)
//!                 \                               /
//!                  +------ snn_chain_router -----+
//!                               |  local port
//!                  snn_node_controller ---- snn_node_config_regs (AXI-Lite: s_axi_cfg)
//!                 /     |      |     \               ^ watchdog supervisor
//!   neuron core  weight   host DMA   snn_barrier_master (master only,
//!   (spikes,     memory   (master    AXI-Lite: s_axi_bar)
//!    tick)       write    only)
//!
//! Same RTL for every FPGA; only IS_MASTER differs. Daughter IDs are assigned
//! by the master at start-up, so all daughters share one bitstream.
//!
//! Watchdogs: every FSM that waits on something outside itself has one. Each
//! expiry triggers that block's recovery and is reported to
//! snn_node_config_regs (register WDOG_EVENTS):
//!   WDOG_EVENTS bit  source
//!     0   link A bridge       (TX starved of credits / RX stuck mid-frame -> link reset)
//!     1   link B bridge
//!     2   router              (sender died mid-frame -> frame aborted)
//!     3   node controller RX  (core/host/memory stopped accepting)
//!     4   node controller TX  (core/host stopped mid-frame -> frame aborted)
//!     5   core timestep       (core_tick_done never came -> DONE with error)
//!     6   enumeration         (ENUM_DONE never came back -> retried)
//!     7   control queue       (inconsistent state -> self-healed)
//!     8   barrier             (master: no progress for TIMEOUT -> run stopped)
//!     9   PHY A               (Pmod PHY only: no blocks / training stuck -> retrain)
//!    10   PHY B
//!    15:11 unused (0)
//! Order the limits so inner watchdogs fire before outer ones:
//!   ROUTER_WATCHDOG_CYCLES < CONTROLLER_WATCHDOG_CYCLES < LINK_WATCHDOG_CYCLES,
//!   and the barrier TIMEOUT longest.
//!
//! irq = barrier interrupt | config-register (watchdog) interrupt.
//!
//! The link_a_phy_* / link_b_phy_* ports are the Aurora 64B/66B framing user
//! interface. Boards with transceivers connect the Aurora IP. The AUP-ZU3
//! (XCZU3EG, no transceivers) uses snn_node_top_aup_zu3, which connects
//! snn_pmod_link_phy ("Aurora over Pmod").
module snn_node_top import snn_pkg::*; #(
    parameter bit          IS_MASTER                     = 1'b0,         //! 1 = master FPGA (enumerates, barrier, host DMA)
    parameter logic [31:0] NEURON_CAPACITY               = 32'd1024,     //! neurons this bitstream can host
    parameter logic [31:0] SYNAPSE_CAPACITY              = 32'd1048576,  //! weights this node can store
    parameter logic [31:0] BRAM_SIZE_KIB                 = 32'd972,      //! on-chip RAM for the core, KiB (XCZU3EG: 216 x 36Kb)
    parameter logic [31:0] DDR_SIZE_MIB                  = 32'd0,        //! external DDR for the core, MiB
    parameter int          LINK_FIFO_ADDR_WIDTH          = 9,            //! log2 of each link bridge's TX / RX FIFO depth (beats)
    parameter int          AUTO_ENUMERATION_DELAY_CYCLES = 1000,         //! master: sys_clk cycles a link must be up before enumeration starts
    parameter int          ROUTER_WATCHDOG_CYCLES        = 4096,         //! router: sys_clk cycles an input may starve mid-frame
    parameter int          CONTROLLER_WATCHDOG_CYCLES    = 8192,         //! node controller RX / TX stream watchdog, sys_clk cycles
    parameter int          LINK_WATCHDOG_CYCLES          = 1 << 20,      //! link bridges: user_clk cycles without progress before a link reset
    parameter int          TICK_WATCHDOG_CYCLES          = 1 << 22,      //! node controller: sys_clk cycles the core may take for one timestep
    parameter int          ENUMERATION_WATCHDOG_CYCLES   = 1 << 18       //! master: sys_clk cycles to wait for ENUM_DONE before retrying
)(
    // ---------------- I/O ----------------
    input  logic        i_rst,                        //! reset level, any clock domain, active high (synchronised into every domain)
    input  logic        i_sys_clk,                    //! system clock

    // PHY link A (Aurora 64B/66B framing interface, link_a_user_clk)
    input  logic        i_link_a_user_clk,            //! link A PHY user clock
    input  logic        i_link_a_phy_channel_up,      //! link A PHY channel up
    output logic [63:0] o_link_a_phy_tx_tdata,        //! to PHY A: beat data
    output logic [7:0]  o_link_a_phy_tx_tkeep,        //! to PHY A: byte keep
    output logic        o_link_a_phy_tx_tlast,        //! to PHY A: last beat of the frame
    output logic        o_link_a_phy_tx_tvalid,       //! to PHY A: beat valid
    input  logic        i_link_a_phy_tx_tready,       //! to PHY A: PHY takes the beat
    input  logic [63:0] i_link_a_phy_rx_tdata,        //! from PHY A: beat data
    input  logic [7:0]  i_link_a_phy_rx_tkeep,        //! from PHY A: byte keep
    input  logic        i_link_a_phy_rx_tlast,        //! from PHY A: last beat of the frame
    input  logic        i_link_a_phy_rx_tvalid,       //! from PHY A: beat valid (no ready)
    output logic        o_link_a_reset_request,       //! to PHY A reset: link A bridge watchdog asks for a re-init

    // PHY link B (Aurora 64B/66B framing interface, link_b_user_clk)
    input  logic        i_link_b_user_clk,            //! link B PHY user clock
    input  logic        i_link_b_phy_channel_up,      //! link B PHY channel up
    output logic [63:0] o_link_b_phy_tx_tdata,        //! to PHY B: beat data
    output logic [7:0]  o_link_b_phy_tx_tkeep,        //! to PHY B: byte keep
    output logic        o_link_b_phy_tx_tlast,        //! to PHY B: last beat of the frame
    output logic        o_link_b_phy_tx_tvalid,       //! to PHY B: beat valid
    input  logic        i_link_b_phy_tx_tready,       //! to PHY B: PHY takes the beat
    input  logic [63:0] i_link_b_phy_rx_tdata,        //! from PHY B: beat data
    input  logic [7:0]  i_link_b_phy_rx_tkeep,        //! from PHY B: byte keep
    input  logic        i_link_b_phy_rx_tlast,        //! from PHY B: last beat of the frame
    input  logic        i_link_b_phy_rx_tvalid,       //! from PHY B: beat valid (no ready)
    output logic        o_link_b_reset_request,       //! to PHY B reset: link B bridge watchdog asks for a re-init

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
    input  logic [1:0]  i_phy_watchdog_toggles,       //! Pmod PHY watchdog events as toggles {B, A} (any clock); 0 for Aurora

    // status
    output logic [7:0]  o_node_id,                    //! this FPGA's chain ID
    output logic [7:0]  o_num_nodes,                  //! number of FPGAs in the chain
    output logic        o_enumeration_done,           //! enumeration complete
    output logic [1:0]  o_link_up,                    //! link status: [0] = link A, [1] = link B (sys_clk)
    output logic [15:0] o_route_dropped_frame_count,  //! router: frames with no deliverable output (saturating)
    output logic [15:0] o_watchdog_event_pulses       //! live watchdog event pulses, WDOG_EVENTS bit map (debug / ILA)
);
    // ---------------- Signals ----------------
    // reset
    logic        sys_rst;                           //! rst synchronised into sys_clk (drives the RESET state of every sys_clk FSM)

    // link bridges <-> router
    logic [63:0] link_a_rx_tdata;                   //! bridge A -> router: beat data
    logic        link_a_rx_tlast;                   //! bridge A -> router: last beat
    logic        link_a_rx_tuser;                   //! bridge A -> router: aborted-frame flag
    logic        link_a_rx_tvalid;                  //! bridge A -> router: beat valid
    logic        link_a_rx_tready;                  //! bridge A -> router: router takes the beat
    logic [63:0] link_a_tx_tdata;                   //! router -> bridge A: beat data
    logic        link_a_tx_tlast;                   //! router -> bridge A: last beat
    logic        link_a_tx_tuser;                   //! router -> bridge A: aborted-frame flag
    logic        link_a_tx_tvalid;                  //! router -> bridge A: beat valid
    logic        link_a_tx_tready;                  //! router -> bridge A: bridge takes the beat
    logic [63:0] link_b_rx_tdata;                   //! bridge B -> router: beat data
    logic        link_b_rx_tlast;                   //! bridge B -> router: last beat
    logic        link_b_rx_tuser;                   //! bridge B -> router: aborted-frame flag
    logic        link_b_rx_tvalid;                  //! bridge B -> router: beat valid
    logic        link_b_rx_tready;                  //! bridge B -> router: router takes the beat
    logic [63:0] link_b_tx_tdata;                   //! router -> bridge B: beat data
    logic        link_b_tx_tlast;                   //! router -> bridge B: last beat
    logic        link_b_tx_tuser;                   //! router -> bridge B: aborted-frame flag
    logic        link_b_tx_tvalid;                  //! router -> bridge B: beat valid
    logic        link_b_tx_tready;                  //! router -> bridge B: bridge takes the beat
    logic        link_a_up;                         //! link A up (sys_clk)
    logic        link_b_up;                         //! link B up (sys_clk)
    logic        link_a_watchdog_pulse;             //! link A bridge watchdog expired
    logic        link_b_watchdog_pulse;             //! link B bridge watchdog expired

    // router <-> node controller
    logic [63:0] local_in_tdata;                    //! controller -> router: beat data
    logic        local_in_tlast;                    //! controller -> router: last beat
    logic        local_in_tuser;                    //! controller -> router: aborted-frame flag
    logic        local_in_tvalid;                   //! controller -> router: beat valid
    logic        local_in_tready;                   //! controller -> router: router takes the beat
    logic [63:0] local_out_tdata;                   //! router -> controller: beat data
    logic        local_out_tlast;                   //! router -> controller: last beat
    logic        local_out_tuser;                   //! router -> controller: aborted-frame flag
    logic [1:0]  local_out_source_port;             //! router -> controller: port the frame arrived on
    logic        local_out_tvalid;                  //! router -> controller: beat valid
    logic        local_out_tready;                  //! router -> controller: controller takes the beat
    logic        node_id_valid;                     //! node_id assigned by enumeration
    logic [1:0]  upstream_port;                     //! port towards the master
    logic [1:0]  downstream_port;                   //! port away from the master
    logic [7:0]  side_a_count;                      //! chain layout: boards on the master's link A side
    logic [7:0]  side_b_count;                      //! chain layout: boards on the master's link B side
    logic        router_watchdog_pulse;             //! router input watchdog expired

    // node controller <-> config registers
    logic        enumeration_write_pulse;           //! controller: identity changed, write it to the config registers
    logic [7:0]  enumeration_write_node_id;         //! node ID to write
    logic [7:0]  enumeration_write_num_nodes;       //! node count to write
    logic [31:0] cfg_job_id;                        //! config registers: job owning this FPGA
    logic        job_write_pulse;                   //! controller: write the job assignment
    logic [31:0] job_write_id;                      //! job ID to write (0 = release)
    logic [31:0] job_write_neurons;                 //! neurons assigned to the job
    logic [31:0] job_write_synapses;                //! synapses assigned to the job
    logic        mid_timestep;                      //! a timestep is in progress
    logic [4:0]  controller_watchdog_pulses;        //! controller watchdogs: {queue_heal, enumeration_retry, tick, tx, rx}

    // node controller <-> barrier master
    logic        barrier_tick_valid;                //! barrier asks for a TICK broadcast
    logic        barrier_tick_ready;                //! controller queued the TICK
    logic [31:0] barrier_tick_job_id;               //! job of the TICK
    logic [31:0] barrier_tick_timestep;             //! timestep of the TICK
    logic        barrier_event_valid;               //! LOAD_ACK / DONE received
    logic [7:0]  barrier_event_opcode;              //! OP_LOAD_ACK or OP_DONE
    logic [7:0]  barrier_event_source_node;         //! node that sent it
    logic        barrier_event_error;               //! its error flag
    logic [31:0] barrier_event_job_id;              //! its job ID
    logic [31:0] barrier_event_value;               //! its value (timestep for DONE)
    logic [63:0] barrier_event_frame_counts;        //! its frame counts (DONE, lost-frame check)
    logic        host_out_frame_pulse;              //! a counted PKT_OUT frame reached the host
    logic        barrier_irq;                       //! barrier interrupt (0 on daughters)
    logic        barrier_watchdog_pulse;            //! barrier watchdog expired (0 on daughters)

    // config registers
    logic        config_irq;                        //! config registers: enabled watchdog event pending

    // PHY watchdog toggles -> sys_clk pulses
    (* ASYNC_REG = "TRUE" *)
    logic [2:0]  phy_a_watchdog_toggle_sync = '0;   //! PHY A watchdog toggle synchroniser (bit 2 = oldest; CDC only, no reset)
    (* ASYNC_REG = "TRUE" *)
    logic [2:0]  phy_b_watchdog_toggle_sync = '0;   //! PHY B watchdog toggle synchroniser (bit 2 = oldest; CDC only, no reset)
    logic        phy_a_watchdog_pulse;              //! PHY A watchdog expired (sys_clk pulse)
    logic        phy_b_watchdog_pulse;              //! PHY B watchdog expired (sys_clk pulse)

    // ---------------- Reset synchroniser ----------------
    snn_reset_synchroniser u_sys_reset_synchroniser (   //! rst into sys_clk (the bridges synchronise it into the link clocks)
        .i_clk(i_sys_clk), .i_rst_in(i_rst), .o_rst_out(sys_rst)
    );

    // ---------------- Assigns ----------------
    // A toggle edge is one PHY watchdog event. The config registers ignore
    // events while they sit in their RESET state.
    assign phy_a_watchdog_pulse = phy_a_watchdog_toggle_sync[2] ^ phy_a_watchdog_toggle_sync[1];
    assign phy_b_watchdog_pulse = phy_b_watchdog_toggle_sync[2] ^ phy_b_watchdog_toggle_sync[1];

    // ---------------- PHY watchdog synchronisers ----------------
    //! Brings the PHY watchdog toggles (PHY clock domains) into sys_clk
    always_ff @(posedge i_sys_clk) begin : phy_watchdog_synchronisers
        phy_a_watchdog_toggle_sync <= {phy_a_watchdog_toggle_sync[1:0], i_phy_watchdog_toggles[0]};
        phy_b_watchdog_toggle_sync <= {phy_b_watchdog_toggle_sync[1:0], i_phy_watchdog_toggles[1]};
    end

    // ---------------- Link bridges ----------------
    snn_link_bridge #(
        .TX_FIFO_ADDR_WIDTH (LINK_FIFO_ADDR_WIDTH),
        .RX_FIFO_ADDR_WIDTH (LINK_FIFO_ADDR_WIDTH),
        .WATCHDOG_CYCLES    (LINK_WATCHDOG_CYCLES)
    ) u_link_a_bridge (
        .i_rst                    (i_rst),
        .i_sys_clk                (i_sys_clk),
        .i_s_axis_tdata           (link_a_tx_tdata),
        .i_s_axis_tlast           (link_a_tx_tlast),
        .i_s_axis_tuser           (link_a_tx_tuser),
        .i_s_axis_tvalid          (link_a_tx_tvalid),
        .o_s_axis_tready          (link_a_tx_tready),
        .o_m_axis_tdata           (link_a_rx_tdata),
        .o_m_axis_tlast           (link_a_rx_tlast),
        .o_m_axis_tuser           (link_a_rx_tuser),
        .o_m_axis_tvalid          (link_a_rx_tvalid),
        .i_m_axis_tready          (link_a_rx_tready),
        .o_sys_link_up            (link_a_up),
        .o_sys_link_reset_request (o_link_a_reset_request),
        .o_sys_watchdog_pulse     (link_a_watchdog_pulse),
        .o_sys_rx_truncated_count (),
        .o_sys_rx_overflow_count  (),
        .o_sys_tx_flush_count     (),
        .o_sys_oversize_count     (),
        .o_sys_watchdog_count     (),
        .i_user_clk               (i_link_a_user_clk),
        .i_phy_channel_up         (i_link_a_phy_channel_up),
        .o_phy_tx_tdata           (o_link_a_phy_tx_tdata),
        .o_phy_tx_tkeep           (o_link_a_phy_tx_tkeep),
        .o_phy_tx_tlast           (o_link_a_phy_tx_tlast),
        .o_phy_tx_tvalid          (o_link_a_phy_tx_tvalid),
        .i_phy_tx_tready          (i_link_a_phy_tx_tready),
        .i_phy_rx_tdata           (i_link_a_phy_rx_tdata),
        .i_phy_rx_tkeep           (i_link_a_phy_rx_tkeep),
        .i_phy_rx_tlast           (i_link_a_phy_rx_tlast),
        .i_phy_rx_tvalid          (i_link_a_phy_rx_tvalid)
    );

    snn_link_bridge #(
        .TX_FIFO_ADDR_WIDTH (LINK_FIFO_ADDR_WIDTH),
        .RX_FIFO_ADDR_WIDTH (LINK_FIFO_ADDR_WIDTH),
        .WATCHDOG_CYCLES    (LINK_WATCHDOG_CYCLES)
    ) u_link_b_bridge (
        .i_rst                    (i_rst),
        .i_sys_clk                (i_sys_clk),
        .i_s_axis_tdata           (link_b_tx_tdata),
        .i_s_axis_tlast           (link_b_tx_tlast),
        .i_s_axis_tuser           (link_b_tx_tuser),
        .i_s_axis_tvalid          (link_b_tx_tvalid),
        .o_s_axis_tready          (link_b_tx_tready),
        .o_m_axis_tdata           (link_b_rx_tdata),
        .o_m_axis_tlast           (link_b_rx_tlast),
        .o_m_axis_tuser           (link_b_rx_tuser),
        .o_m_axis_tvalid          (link_b_rx_tvalid),
        .i_m_axis_tready          (link_b_rx_tready),
        .o_sys_link_up            (link_b_up),
        .o_sys_link_reset_request (o_link_b_reset_request),
        .o_sys_watchdog_pulse     (link_b_watchdog_pulse),
        .o_sys_rx_truncated_count (),
        .o_sys_rx_overflow_count  (),
        .o_sys_tx_flush_count     (),
        .o_sys_oversize_count     (),
        .o_sys_watchdog_count     (),
        .i_user_clk               (i_link_b_user_clk),
        .i_phy_channel_up         (i_link_b_phy_channel_up),
        .o_phy_tx_tdata           (o_link_b_phy_tx_tdata),
        .o_phy_tx_tkeep           (o_link_b_phy_tx_tkeep),
        .o_phy_tx_tlast           (o_link_b_phy_tx_tlast),
        .o_phy_tx_tvalid          (o_link_b_phy_tx_tvalid),
        .i_phy_tx_tready          (i_link_b_phy_tx_tready),
        .i_phy_rx_tdata           (i_link_b_phy_rx_tdata),
        .i_phy_rx_tkeep           (i_link_b_phy_rx_tkeep),
        .i_phy_rx_tlast           (i_link_b_phy_rx_tlast),
        .i_phy_rx_tvalid          (i_link_b_phy_rx_tvalid)
    );

    // ---------------- Router ----------------
    snn_chain_router #(
        .WATCHDOG_CYCLES (ROUTER_WATCHDOG_CYCLES)
    ) u_router (
        .i_clk                    (i_sys_clk),
        .i_rst                    (sys_rst),
        .i_node_id                (o_node_id),
        .i_node_id_valid          (node_id_valid),
        .i_upstream_port          (upstream_port),
        .i_downstream_port        (downstream_port),
        .i_side_a_count           (side_a_count),
        .i_side_b_count           (side_b_count),
        .i_link_up                (o_link_up),
        .i_local_in_tdata         (local_in_tdata),
        .i_local_in_tlast         (local_in_tlast),
        .i_local_in_tuser         (local_in_tuser),
        .i_local_in_tvalid        (local_in_tvalid),
        .o_local_in_tready        (local_in_tready),
        .o_local_out_tdata        (local_out_tdata),
        .o_local_out_tlast        (local_out_tlast),
        .o_local_out_tuser        (local_out_tuser),
        .o_local_out_source_port  (local_out_source_port),
        .o_local_out_tvalid       (local_out_tvalid),
        .i_local_out_tready       (local_out_tready),
        .i_link_a_in_tdata        (link_a_rx_tdata),
        .i_link_a_in_tlast        (link_a_rx_tlast),
        .i_link_a_in_tuser        (link_a_rx_tuser),
        .i_link_a_in_tvalid       (link_a_rx_tvalid),
        .o_link_a_in_tready       (link_a_rx_tready),
        .o_link_a_out_tdata       (link_a_tx_tdata),
        .o_link_a_out_tlast       (link_a_tx_tlast),
        .o_link_a_out_tuser       (link_a_tx_tuser),
        .o_link_a_out_tvalid      (link_a_tx_tvalid),
        .i_link_a_out_tready      (link_a_tx_tready),
        .i_link_b_in_tdata        (link_b_rx_tdata),
        .i_link_b_in_tlast        (link_b_rx_tlast),
        .i_link_b_in_tuser        (link_b_rx_tuser),
        .i_link_b_in_tvalid       (link_b_rx_tvalid),
        .o_link_b_in_tready       (link_b_rx_tready),
        .o_link_b_out_tdata       (link_b_tx_tdata),
        .o_link_b_out_tlast       (link_b_tx_tlast),
        .o_link_b_out_tuser       (link_b_tx_tuser),
        .o_link_b_out_tvalid      (link_b_tx_tvalid),
        .i_link_b_out_tready      (link_b_tx_tready),
        .o_dropped_frame_count    (o_route_dropped_frame_count),
        .o_forwarded_frame_count  (),
        .o_aborted_frame_count    (),
        .o_watchdog_expired_pulse (router_watchdog_pulse)
    );

    // ---------------- Node controller ----------------
    snn_node_controller #(
        .IS_MASTER                     (IS_MASTER),
        .AUTO_ENUMERATION_DELAY_CYCLES (AUTO_ENUMERATION_DELAY_CYCLES),
        .WATCHDOG_CYCLES               (CONTROLLER_WATCHDOG_CYCLES),
        .TICK_WATCHDOG_CYCLES          (TICK_WATCHDOG_CYCLES),
        .ENUMERATION_WATCHDOG_CYCLES   (ENUMERATION_WATCHDOG_CYCLES)
    ) u_controller (
        .i_clk                         (i_sys_clk),
        .i_rst                         (sys_rst),
        .i_link_up                     (o_link_up),
        .i_rx_tdata                    (local_out_tdata),
        .i_rx_tlast                    (local_out_tlast),
        .i_rx_tuser                    (local_out_tuser),
        .i_rx_source_port              (local_out_source_port),
        .i_rx_tvalid                   (local_out_tvalid),
        .o_rx_tready                   (local_out_tready),
        .o_tx_tdata                    (local_in_tdata),
        .o_tx_tlast                    (local_in_tlast),
        .o_tx_tuser                    (local_in_tuser),
        .o_tx_tvalid                   (local_in_tvalid),
        .i_tx_tready                   (local_in_tready),
        .o_node_id                     (o_node_id),
        .o_node_id_valid               (node_id_valid),
        .o_num_nodes                   (o_num_nodes),
        .o_upstream_port               (upstream_port),
        .o_downstream_port             (downstream_port),
        .o_side_a_count                (side_a_count),
        .o_side_b_count                (side_b_count),
        .o_enumeration_done            (o_enumeration_done),
        .i_enumeration_start           (i_enumeration_start),
        .o_enumeration_write_pulse     (enumeration_write_pulse),
        .o_enumeration_write_node_id   (enumeration_write_node_id),
        .o_enumeration_write_num_nodes (enumeration_write_num_nodes),
        .i_cfg_job_id                  (cfg_job_id),
        .o_job_write_pulse             (job_write_pulse),
        .o_job_write_id                (job_write_id),
        .o_job_write_neurons           (job_write_neurons),
        .o_job_write_synapses          (job_write_synapses),
        .o_core_in_tdata               (o_core_in_tdata),
        .o_core_in_tlast               (o_core_in_tlast),
        .o_core_in_tuser               (o_core_in_tuser),
        .o_core_in_tvalid              (o_core_in_tvalid),
        .i_core_in_tready              (i_core_in_tready),
        .i_core_out_tdata              (i_core_out_tdata),
        .i_core_out_tlast              (i_core_out_tlast),
        .i_core_out_tvalid             (i_core_out_tvalid),
        .o_core_out_tready             (o_core_out_tready),
        .o_core_tick_pulse             (o_core_tick_pulse),
        .o_core_tick_timestep          (o_core_tick_timestep),
        .i_core_tick_done              (i_core_tick_done),
        .o_mid_timestep                (mid_timestep),
        .o_weight_write_valid          (o_weight_write_valid),
        .o_weight_write_addr           (o_weight_write_addr),
        .o_weight_write_data           (o_weight_write_data),
        .i_weight_write_ready          (i_weight_write_ready),
        .i_weight_memory_idle          (i_weight_memory_idle),
        .i_host_in_tdata               (i_host_in_tdata),
        .i_host_in_tlast               (i_host_in_tlast),
        .i_host_in_tvalid              (i_host_in_tvalid),
        .o_host_in_tready              (o_host_in_tready),
        .o_host_out_tdata              (o_host_out_tdata),
        .o_host_out_tlast              (o_host_out_tlast),
        .o_host_out_tuser              (o_host_out_tuser),
        .o_host_out_tvalid             (o_host_out_tvalid),
        .i_host_out_tready             (i_host_out_tready),
        .i_barrier_tick_valid          (barrier_tick_valid),
        .o_barrier_tick_ready          (barrier_tick_ready),
        .i_barrier_tick_job_id         (barrier_tick_job_id),
        .i_barrier_tick_timestep       (barrier_tick_timestep),
        .o_barrier_event_valid         (barrier_event_valid),
        .o_barrier_event_opcode        (barrier_event_opcode),
        .o_barrier_event_source_node   (barrier_event_source_node),
        .o_barrier_event_error         (barrier_event_error),
        .o_barrier_event_job_id        (barrier_event_job_id),
        .o_barrier_event_value         (barrier_event_value),
        .o_barrier_event_frame_counts  (barrier_event_frame_counts),
        .o_host_out_frame_pulse        (host_out_frame_pulse),
        .o_rx_drop_count               (),
        .o_tick_overrun_count          (),
        .o_watchdog_events             (controller_watchdog_pulses)
    );

    // ---------------- Barrier master (master only) ----------------
    generate
        if (IS_MASTER) begin : g_barrier
            snn_barrier_master u_barrier_master (
                .i_clk                  (i_sys_clk),
                .i_rst                  (sys_rst),
                .i_s_axi_awaddr         (i_s_axi_bar_awaddr),
                .i_s_axi_awvalid        (i_s_axi_bar_awvalid),
                .o_s_axi_awready        (o_s_axi_bar_awready),
                .i_s_axi_wdata          (i_s_axi_bar_wdata),
                .i_s_axi_wstrb          (i_s_axi_bar_wstrb),
                .i_s_axi_wvalid         (i_s_axi_bar_wvalid),
                .o_s_axi_wready         (o_s_axi_bar_wready),
                .o_s_axi_bresp          (o_s_axi_bar_bresp),
                .o_s_axi_bvalid         (o_s_axi_bar_bvalid),
                .i_s_axi_bready         (i_s_axi_bar_bready),
                .i_s_axi_araddr         (i_s_axi_bar_araddr),
                .i_s_axi_arvalid        (i_s_axi_bar_arvalid),
                .o_s_axi_arready        (o_s_axi_bar_arready),
                .o_s_axi_rdata          (o_s_axi_bar_rdata),
                .o_s_axi_rresp          (o_s_axi_bar_rresp),
                .o_s_axi_rvalid         (o_s_axi_bar_rvalid),
                .i_s_axi_rready         (i_s_axi_bar_rready),
                .o_tick_valid           (barrier_tick_valid),
                .i_tick_ready           (barrier_tick_ready),
                .o_tick_job_id          (barrier_tick_job_id),
                .o_tick_timestep        (barrier_tick_timestep),
                .i_event_valid          (barrier_event_valid),
                .i_event_opcode         (barrier_event_opcode),
                .i_event_source_node    (barrier_event_source_node),
                .i_event_job_id         (barrier_event_job_id),
                .i_event_value          (barrier_event_value),
                .i_event_error          (barrier_event_error),
                .i_event_frame_counts   (barrier_event_frame_counts),
                .i_host_out_frame_pulse (host_out_frame_pulse),
                .o_irq                  (barrier_irq),
                .o_watchdog_event_pulse (barrier_watchdog_pulse)
            );
        end else begin : g_no_barrier
            // daughters: no barrier, AXI-Lite port tied off
            assign barrier_tick_valid     = 1'b0;
            assign barrier_tick_job_id    = '0;
            assign barrier_tick_timestep  = '0;
            assign barrier_irq            = 1'b0;
            assign barrier_watchdog_pulse = 1'b0;
            assign o_s_axi_bar_awready      = 1'b0;
            assign o_s_axi_bar_wready       = 1'b0;
            assign o_s_axi_bar_bresp        = 2'b00;
            assign o_s_axi_bar_bvalid       = 1'b0;
            assign o_s_axi_bar_arready      = 1'b0;
            assign o_s_axi_bar_rdata        = '0;
            assign o_s_axi_bar_rresp        = 2'b00;
            assign o_s_axi_bar_rvalid       = 1'b0;
        end
    endgenerate

    // ---------------- Config / status registers + watchdog supervisor ----------------
    snn_node_config_regs #(
        .NEURON_CAPACITY   (NEURON_CAPACITY),
        .SYNAPSE_CAPACITY  (SYNAPSE_CAPACITY),
        .BRAM_SIZE_KIB     (BRAM_SIZE_KIB),
        .DDR_SIZE_MIB      (DDR_SIZE_MIB),
        .NUM_LINKS         (2),
        .IS_MASTER_DEFAULT (IS_MASTER),
        .NUM_WATCHDOGS     (16)
    ) u_config_regs (
        .i_clk                      (i_sys_clk),
        .i_rst                      (sys_rst),
        .i_s_axi_awaddr             (i_s_axi_cfg_awaddr),
        .i_s_axi_awvalid            (i_s_axi_cfg_awvalid),
        .o_s_axi_awready            (o_s_axi_cfg_awready),
        .i_s_axi_wdata              (i_s_axi_cfg_wdata),
        .i_s_axi_wstrb              (i_s_axi_cfg_wstrb),
        .i_s_axi_wvalid             (i_s_axi_cfg_wvalid),
        .o_s_axi_wready             (o_s_axi_cfg_wready),
        .o_s_axi_bresp              (o_s_axi_cfg_bresp),
        .o_s_axi_bvalid             (o_s_axi_cfg_bvalid),
        .i_s_axi_bready             (i_s_axi_cfg_bready),
        .i_s_axi_araddr             (i_s_axi_cfg_araddr),
        .i_s_axi_arvalid            (i_s_axi_cfg_arvalid),
        .o_s_axi_arready            (o_s_axi_cfg_arready),
        .o_s_axi_rdata              (o_s_axi_cfg_rdata),
        .o_s_axi_rresp              (o_s_axi_cfg_rresp),
        .o_s_axi_rvalid             (o_s_axi_cfg_rvalid),
        .i_s_axi_rready             (i_s_axi_cfg_rready),
        .i_enumeration_write        (enumeration_write_pulse),
        .i_enumeration_node_id      (enumeration_write_node_id),
        .i_enumeration_num_nodes    (enumeration_write_num_nodes),
        .i_job_assign_write         (job_write_pulse),
        .i_job_assign_job_id        (job_write_id),
        .i_job_assign_neurons_used  (job_write_neurons),
        .i_job_assign_synapses_used (job_write_synapses),
        .i_core_mid_timestep        (mid_timestep),
        .i_core_timestep            (i_core_timestep),
        .i_link_up                  (o_link_up),
        .i_side_a_count             (side_a_count),
        .i_side_b_count             (side_b_count),
        .i_watchdog_event_pulses    (o_watchdog_event_pulses),
        .o_node_id                  (),
        .o_num_nodes                (),
        .o_is_master                (),
        .o_id_valid                 (),
        .o_node_enable              (),
        .o_soft_reset_pulse         (),
        .o_busy                     (),
        .o_job_id                   (cfg_job_id),
        .o_neurons_free             (),
        .o_synapses_over_threshold  (),
        .o_irq                      (config_irq)
    );

    // ---------------- Final assigns ----------------
    // Pure wiring: every source below is already a submodule output.
    assign o_link_up = {link_b_up, link_a_up};
    // WDOG_EVENTS bit map (see header)
    assign o_watchdog_event_pulses = {5'd0,
                                    phy_b_watchdog_pulse,              // 10
                                    phy_a_watchdog_pulse,              //  9
                                    barrier_watchdog_pulse,            //  8
                                    controller_watchdog_pulses[4],     //  7 control queue
                                    controller_watchdog_pulses[3],     //  6 enumeration
                                    controller_watchdog_pulses[2],     //  5 core timestep
                                    controller_watchdog_pulses[1],     //  4 controller TX
                                    controller_watchdog_pulses[0],     //  3 controller RX
                                    router_watchdog_pulse,             //  2
                                    link_b_watchdog_pulse,             //  1
                                    link_a_watchdog_pulse};            //  0
    assign o_irq = barrier_irq | config_irq;
endmodule
