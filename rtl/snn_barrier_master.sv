// ---------------------------------------------------------------------------
// snn_barrier_master - load barrier + timestep barrier (master FPGA only)
// ---------------------------------------------------------------------------
//! Load barrier and timestep barrier of the master FPGA, controlled by the
//! Cortex-A53 over AXI4-Lite.
//!
//! Sequence the software follows:
//!   1. write JOB_ID, NODES_IN_JOB, NUM_TIMESTEPS (+ TIMEOUT, STEP_MODE)
//!   2. CTRL.arm_load -> state BARRIER_LOADING, acknowledge counters cleared
//!   3. DMA to every node of the job: JOB_ASSIGN, PKT_WR weight frames, then
//!      LOAD_END. Each node answers LOAD_ACK once its writes are done.
//!   4. When LOAD_ACK has arrived from NODES_IN_JOB distinct nodes,
//!      STATUS.loaded = 1. Only now is CTRL.start accepted. A start before
//!      that is refused and sets STATUS.err_start_early.
//!   5. Run: for t = 0 .. NUM_TIMESTEPS-1
//!        broadcast TICK(job, t)
//!        wait for DONE(job, t) from NODES_IN_JOB distinct nodes
//!      In STEP_MODE it pauses after every timestep (STATUS.paused) so
//!      software can inject input spikes, then CTRL.continue.
//!   6. STATUS.finished, irq. Weights stay loaded: CTRL.start runs it again.
//!
//! Why no per-spike acknowledgements are needed: links and the router keep
//! frames in order, every node sends DONE(t) behind its last spike of t, and
//! the chain gives exactly one path between any two nodes. So once the master
//! has every DONE(t), every spike of t is already ahead of TICK(t+1) on every
//! path.
//!
//! Lost-frame check: the barrier proves that no spike frame was lost whole,
//! which nothing else can see (a frame that vanishes inside a link
//! re-initialisation leaves no error marker behind). Every DONE(t) carries the
//! node's counted-frame totals (snn_pkg DONE_COUNT_*): frames it sent in t, and
//! frames its core received completely before TICK(t), i.e. the spikes of t-1.
//! When the last DONE(t) arrives (t >= 1):
//!   sum of received (from the DONE(t)s)
//!     == sum of unicast + broadcast x NODES_IN_JOB (from the DONE(t-1)s)
//! and, for the whole run so far, PKT_OUT frames delivered to the host ==
//! PKT_OUT frames sent. A mismatch sets err_frame_loss and stops the run
//! (software aborts and reruns). The spikes of the LAST timestep are not
//! checked: no timestep consumes them. Requirements: every node that receives
//! counted spike frames is in the job (nodes without a job do not count), and
//! with broadcast spikes every node with a job belongs to this job.
//!
//! Register map (byte offsets)
//!   0x00 CTRL          W   [0] arm_load [1] start [2] abort [3] continue
//!                      RW  [8] step_mode [9] frame_check_off (1 = no lost-frame check)
//!   0x04 JOB_ID        RW
//!   0x08 NODES_IN_JOB  RW
//!   0x0C NUM_TIMESTEPS RW
//!   0x10 TIMEOUT       RW  watchdog: max cycles without progress while
//!                          loading, sending a TICK or waiting for DONEs. 0 = off
//!   0x14 STATUS        RO  [0] loading [1] loaded [2] running [3] finished
//!                          [4] paused
//!                      W1C [8] err_start_early [9] err_timeout [10] err_unexpected
//!                          [11] err_node_fail (a node's DONE carried its error
//!                               flag: core watchdog) -> run stopped, see FAIL_SRC
//!                          [12] err_load_bad  (a node's LOAD_ACK carried its
//!                               error flag: aborted/failed weight writes) -> not loaded
//!                          [13] err_frame_loss (lost-frame check failed: sent != received)
//!                               -> run stopped, CUR_T = the timestep whose check failed
//!   0x18 CUR_T         RO  timestep in progress / completed count
//!   0x1C LOAD_ACKS     RO
//!   0x20 DONE_COUNT    RO  DONEs received for CUR_T
//!   0x24 RUN_CYCLES    RO  clock cycles of the last/current run
//!   0x28 IRQ_EN        RW  [0] finished [1] any error [2] paused
//!   0x2C LAST_SRC      RO  node ID of the last LOAD_ACK/DONE (debug)
//!   0x30 FAIL_SRC      RO  node ID that caused err_node_fail / err_load_bad
//!                          (latched on the first failure, held until cleared)
//!   0x34 FRAME_CHECK   RO  last spike-frame check: [15:0] frames expected, [31:16] received
//!   0x38 OUT_FRAMES    RO  this run: [15:0] PKT_OUT frames sent, [31:16] delivered to the host
//!
//! FSM (barrier_state):
//!   BARRIER_RESET (held while rst is high; every register cleared)
//!   -> BARRIER_IDLE -> BARRIER_LOADING -> BARRIER_IDLE (loaded)
//!   -> BARRIER_SEND_TICK <-> BARRIER_WAIT_DONE (-> BARRIER_PAUSED)
//! Priority each cycle: rst > (BARRIER_RESET -> BARRIER_IDLE) > abort >
//! watchdog expiry > arm > start > the per-state transitions. Every illegal
//! encoding goes through BARRIER_RESET to BARRIER_IDLE: the barrier and its
//! registers are reset (a run in progress is abandoned) and err_unexpected is
//! set afterwards so software sees the upset. One watchdog
//! (TIMEOUT) covers BARRIER_LOADING, BARRIER_SEND_TICK and BARRIER_WAIT_DONE;
//! on expiry err_timeout is set and the FSM returns to BARRIER_IDLE, so
//! software always regains control.
`timescale 1ns/1ps
module snn_barrier_master import snn_pkg::*; (
    // ---------------- I/O ----------------
    input  logic        i_clk,                       //! system clock
    input  logic        i_rst,                       //! synchronous reset, active high
    // AXI4-Lite slave (from the A53)
    input  logic [7:0]  i_s_axi_awaddr,              //! write byte address
    input  logic        i_s_axi_awvalid,             //! write address valid
    output logic        o_s_axi_awready,             //! write address ready
    input  logic [31:0] i_s_axi_wdata,               //! write data
    input  logic [3:0]  i_s_axi_wstrb,               //! write byte strobes
    input  logic        i_s_axi_wvalid,              //! write data valid
    output logic        o_s_axi_wready,              //! write data ready
    output logic [1:0]  o_s_axi_bresp,               //! write response, always OKAY
    output logic        o_s_axi_bvalid,              //! write response valid
    input  logic        i_s_axi_bready,              //! write response ready
    input  logic [7:0]  i_s_axi_araddr,              //! read byte address
    input  logic        i_s_axi_arvalid,             //! read address valid
    output logic        o_s_axi_arready,             //! read address ready
    output logic [31:0] o_s_axi_rdata,               //! read data
    output logic [1:0]  o_s_axi_rresp,               //! read response, always OKAY
    output logic        o_s_axi_rvalid,              //! read data valid
    input  logic        i_s_axi_rready,              //! read data ready
    // TICK requests to the node controller
    output logic        o_tick_valid,                //! broadcast TICK(tick_job_id, tick_timestep) requested
    input  logic        i_tick_ready,                //! node controller accepted the TICK
    output logic [31:0] o_tick_job_id,               //! job of the TICK
    output logic [31:0] o_tick_timestep,             //! timestep of the TICK
    // LOAD_ACK / DONE events from the node controller
    input  logic        i_event_valid,               //! 1-cycle: a LOAD_ACK or DONE control frame arrived
    input  logic [7:0]  i_event_opcode,              //! control opcode (OP_LOAD_ACK / OP_DONE)
    input  logic [7:0]  i_event_source_node,         //! node ID that sent the frame
    input  logic [31:0] i_event_job_id,              //! job the frame refers to
    input  logic [31:0] i_event_value,               //! DONE: the completed timestep
    input  logic        i_event_error,               //! the frame's error flag (bad load / failed timestep)
    input  logic [63:0] i_event_frame_counts,        //! DONE: counted-frame totals (snn_pkg DONE_COUNT_*)
    input  logic        i_host_out_frame_pulse,      //! a counted PKT_OUT frame reached the host complete
    // to the A53 / watchdog supervisor
    output logic        o_irq,                       //! interrupt: finished / any error / paused, per IRQ_EN (registered)
    output logic        o_watchdog_event_pulse       //! 1-cycle pulse: the barrier watchdog expired
);
    // ---------------- Signals ----------------
    typedef enum logic [2:0] {
        BARRIER_RESET     = 3'd0,                  //! in reset: every register cleared, no commands
        BARRIER_IDLE      = 3'd1,                  //! nothing running (loaded or not)
        BARRIER_LOADING   = 3'd2,                  //! collecting LOAD_ACKs
        BARRIER_SEND_TICK = 3'd3,                  //! TICK(t) offered to the node controller
        BARRIER_WAIT_DONE = 3'd4,                  //! collecting DONE(t)
        BARRIER_PAUSED    = 3'd5                   //! step mode: waiting for CTRL.continue
    } barrier_state_e;                             //! barrier FSM states

    localparam logic [5:0] REG_CTRL          = 6'h00;  //! word index of CTRL
    localparam logic [5:0] REG_JOB_ID        = 6'h01;  //! word index of JOB_ID
    localparam logic [5:0] REG_NODES_IN_JOB  = 6'h02;  //! word index of NODES_IN_JOB
    localparam logic [5:0] REG_NUM_TIMESTEPS = 6'h03;  //! word index of NUM_TIMESTEPS
    localparam logic [5:0] REG_TIMEOUT       = 6'h04;  //! word index of TIMEOUT
    localparam logic [5:0] REG_STATUS        = 6'h05;  //! word index of STATUS
    localparam logic [5:0] REG_CUR_T         = 6'h06;  //! word index of CUR_T
    localparam logic [5:0] REG_LOAD_ACKS     = 6'h07;  //! word index of LOAD_ACKS
    localparam logic [5:0] REG_DONE_COUNT    = 6'h08;  //! word index of DONE_COUNT
    localparam logic [5:0] REG_RUN_CYCLES    = 6'h09;  //! word index of RUN_CYCLES
    localparam logic [5:0] REG_IRQ_EN        = 6'h0A;  //! word index of IRQ_EN
    localparam logic [5:0] REG_LAST_SRC      = 6'h0B;  //! word index of LAST_SRC
    localparam logic [5:0] REG_FAIL_SRC      = 6'h0C;  //! word index of FAIL_SRC
    localparam logic [5:0] REG_FRAME_CHECK   = 6'h0D;  //! word index of FRAME_CHECK
    localparam logic [5:0] REG_OUT_FRAMES    = 6'h0E;  //! word index of OUT_FRAMES

    (* fsm_safe_state = "reset_state" *)
    barrier_state_e barrier_state = BARRIER_RESET; //! barrier FSM current state
    barrier_state_e barrier_next_state;            //! barrier FSM next state (combinational)
    logic           barrier_in_reset;              //! FSM is in BARRIER_RESET: clear every register
    logic           illegal_state_seen = 1'b0;     //! previous cycle held an illegal encoding (BARRIER_RESET entered by self-healing, not rst)

    // register bus from the AXI4-Lite slave
    logic         register_write_pulse;            //! 1-cycle: apply a register write
    logic [5:0]   register_write_index;            //! word index of the write
    logic [31:0]  register_write_data;             //! write data
    logic [3:0]   register_write_strobe;           //! write byte enables
    logic [5:0]   register_read_index;             //! word index of the read
    logic [31:0]  register_read_data;              //! read data (combinational mux)

    // software configuration registers
    logic [31:0]  config_job_id;                   //! JOB_ID register
    logic [31:0]  config_node_count;               //! NODES_IN_JOB register
    logic [31:0]  config_timestep_count;           //! NUM_TIMESTEPS register
    logic [31:0]  config_timeout_cycles;           //! TIMEOUT register (watchdog limit, 0 = off)
    logic         config_step_mode;                //! CTRL[8] step_mode
    logic         config_frame_check_off;          //! CTRL[9] frame_check_off
    logic [2:0]   config_irq_enable;               //! IRQ_EN: [0] finished [1] any error [2] paused

    // job / run parameters latched when the load is armed / the run starts
    logic [31:0]  active_job_id;                   //! job being loaded / run (latched at arm)
    logic [31:0]  active_node_count;               //! nodes in the job (latched at arm)
    logic [31:0]  active_timestep_count;           //! timesteps of the run (latched at start)

    // barrier progress
    logic         weights_loaded;                  //! STATUS.loaded: every node acknowledged its weights
    logic         run_finished;                    //! STATUS.finished: last run completed every timestep
    logic [31:0]  current_timestep;                //! CUR_T: timestep in progress / completed count
    logic [31:0]  load_ack_count;                  //! LOAD_ACKS: distinct nodes that acknowledged the load
    logic [31:0]  done_count;                      //! DONE_COUNT: distinct nodes that sent DONE(current_timestep)
    logic [31:0]  run_cycle_count;                 //! RUN_CYCLES: clock cycles of the last/current run
    logic [255:0] node_answered;                   //! one bit per node ID: already answered this load / timestep
    logic [7:0]   last_source_node;                //! LAST_SRC: node ID of the last event
    logic [7:0]   failed_source_node;              //! FAIL_SRC: node ID of the first reported failure

    // lost-frame check (16-bit wrapping sums, like the counters in the nodes)
    logic [15:0]  spike_frames_announced;          //! deliveries announced by the DONE(current_timestep)s so far
    logic [15:0]  spike_frames_expected;           //! deliveries announced for timestep current_timestep - 1
    logic [15:0]  spike_frames_received;           //! receptions reported by the DONE(current_timestep)s so far
    logic [15:0]  out_frames_sent;                 //! PKT_OUT frames announced in this run
    logic [15:0]  out_frames_delivered;            //! PKT_OUT frames delivered to the host in this run
    logic [15:0]  checked_spike_expected;          //! FRAME_CHECK[15:0]: expected frames of the last check
    logic [15:0]  checked_spike_received;          //! FRAME_CHECK[31:16]: received frames of the last check
    logic [15:0]  event_deliveries;                //! deliveries the DONE event announces: unicast + broadcast x nodes
    logic [15:0]  received_total;                  //! receptions including the DONE event
    logic [15:0]  out_sent_total;                  //! PKT_OUT frames sent including the DONE event
    logic [15:0]  out_delivered_total;             //! PKT_OUT frames delivered including this cycle's pulse
    logic         frame_loss;                      //! the last DONE of a timestep arrived and the counts disagree

    // sticky error flags (STATUS[12:8], write 1 to clear)
    logic         error_start_early;               //! start refused: weights not loaded or not idle
    logic         error_timeout;                   //! watchdog expired
    logic         error_unexpected;                //! stray / duplicate / stale event, arm while running, illegal state
    logic         error_node_fail;                 //! a node's DONE carried its error flag
    logic         error_load_bad;                  //! a node's LOAD_ACK carried its error flag
    logic         error_frame_loss;                //! the lost-frame check failed

    // decoded commands (CTRL write, byte 0)
    logic         control_write;                   //! write to CTRL byte 0 this cycle
    logic         command_arm;                     //! CTRL.arm_load written as 1
    logic         command_start;                   //! CTRL.start written as 1
    logic         command_abort;                   //! CTRL.abort written as 1
    logic         command_continue;                //! CTRL.continue written as 1

    // what happens this cycle, after the priority abort > watchdog > arm > start > state
    logic         watchdog_expired;                //! barrier watchdog expiry pulse
    logic         arm_accepted;                    //! arm takes effect
    logic         start_requested;                 //! start is the winning command
    logic         start_accepted;                  //! start accepted: loaded and idle
    logic         start_refused;                   //! start refused: sets error_start_early
    logic         no_command;                      //! no abort / expiry / arm / start: the state handles events
    logic         barrier_running;                 //! STATUS.running: sending, waiting or paused
    logic         is_load_ack;                     //! event is a LOAD_ACK
    logic         is_done;                         //! event is a DONE
    logic         new_source;                      //! event's node has not answered yet
    logic         load_ack_matches;                //! LOAD_ACK for the active job from a new node
    logic         done_matches;                    //! DONE for the active job and current timestep from a new node
    logic         load_ack_failed;                 //! matching LOAD_ACK with its error flag while loading
    logic         load_ack_accepted;               //! matching healthy LOAD_ACK while loading
    logic         load_complete;                   //! the last missing LOAD_ACK arrived
    logic         tick_accepted;                   //! TICK handshake while sending
    logic         done_failed;                     //! matching DONE with its error flag while waiting
    logic         done_accepted;                   //! matching healthy DONE while waiting
    logic         timestep_complete;               //! the last missing DONE(current_timestep) arrived
    logic         run_complete;                    //! the last timestep of the run completed
    logic         unexpected_event;                //! event that does not fit the current state
    logic         illegal_state;                   //! barrier_state holds an illegal encoding
    logic         first_failure;                   //! no node failure latched yet (FAIL_SRC may be written)

    logic         tick_valid_reg;                  //! output register for tick_valid
    logic         irq_reg;                         //! output register for irq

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

    // ---------------- Watchdog ----------------
    snn_progress_watchdog #(.COUNT_WIDTH(32)) u_barrier_watchdog (
        .i_clk(i_clk), .i_rst(i_rst),
        .i_limit_cycles(config_timeout_cycles),
        .i_arm(barrier_state == BARRIER_LOADING || barrier_state == BARRIER_SEND_TICK ||
             barrier_state == BARRIER_WAIT_DONE),
        .i_progress((barrier_state == BARRIER_SEND_TICK && i_tick_ready) || is_load_ack || is_done),
        .o_expired_pulse(watchdog_expired));

    // ---------------- Assigns ----------------
    assign barrier_in_reset = (barrier_state == BARRIER_RESET);

    // commands
    assign control_write    = register_write_pulse && register_write_index == REG_CTRL && register_write_strobe[0];
    assign command_arm      = control_write && register_write_data[0];
    assign command_start    = control_write && register_write_data[1];
    assign command_abort    = control_write && register_write_data[2];
    assign command_continue = control_write && register_write_data[3];

    assign arm_accepted    = !command_abort && !watchdog_expired && command_arm;
    assign start_requested = !command_abort && !watchdog_expired && !command_arm && command_start;
    assign start_accepted  = start_requested && weights_loaded && barrier_state == BARRIER_IDLE;
    assign start_refused   = start_requested && !(weights_loaded && barrier_state == BARRIER_IDLE);
    assign no_command      = !command_abort && !watchdog_expired && !command_arm && !command_start;

    assign barrier_running = (barrier_state == BARRIER_SEND_TICK) || (barrier_state == BARRIER_WAIT_DONE) ||
                             (barrier_state == BARRIER_PAUSED);

    // node events
    assign is_load_ack      = i_event_valid && i_event_opcode == OP_LOAD_ACK;
    assign is_done          = i_event_valid && i_event_opcode == OP_DONE;
    assign new_source       = !node_answered[i_event_source_node];
    assign load_ack_matches = is_load_ack && i_event_job_id == active_job_id && new_source;
    assign done_matches     = is_done && i_event_job_id == active_job_id && i_event_value == current_timestep &&
                              new_source;

    assign load_ack_failed   = no_command && barrier_state == BARRIER_LOADING && load_ack_matches && i_event_error;
    assign load_ack_accepted = no_command && barrier_state == BARRIER_LOADING && load_ack_matches && !i_event_error;
    assign load_complete     = load_ack_accepted && (load_ack_count + 1 == active_node_count);
    assign tick_accepted     = no_command && barrier_state == BARRIER_SEND_TICK && i_tick_ready;
    assign done_failed       = no_command && barrier_state == BARRIER_WAIT_DONE && done_matches && i_event_error;
    assign done_accepted     = no_command && barrier_state == BARRIER_WAIT_DONE && done_matches && !i_event_error;
    assign timestep_complete = done_accepted && (done_count + 1 == active_node_count);
    assign run_complete      = timestep_complete && (current_timestep + 1 == active_timestep_count) && !frame_loss;

    // lost-frame check
    assign event_deliveries    = i_event_frame_counts[DONE_COUNT_UNICAST +: 16] +
                                 16'(i_event_frame_counts[DONE_COUNT_BROADCAST +: 16] * active_node_count[15:0]);
    assign received_total      = spike_frames_received + i_event_frame_counts[DONE_COUNT_RECEIVED +: 16];
    assign out_sent_total      = out_frames_sent + i_event_frame_counts[DONE_COUNT_OUTPUT +: 16];
    assign out_delivered_total = out_frames_delivered + (i_host_out_frame_pulse ? 16'd1 : 16'd0);
    assign frame_loss          = timestep_complete && !config_frame_check_off &&
                                 ((current_timestep != 0 && received_total != spike_frames_expected) ||
                                  out_sent_total != out_delivered_total);

    assign illegal_state    = !(barrier_state == BARRIER_RESET ||
                                barrier_state == BARRIER_IDLE || barrier_state == BARRIER_LOADING ||
                                barrier_state == BARRIER_SEND_TICK || barrier_state == BARRIER_WAIT_DONE ||
                                barrier_state == BARRIER_PAUSED);
    // SEND_TICK and PAUSED ignore events; WAIT_DONE ignores nothing but LOAD_ACK/DONE
    assign unexpected_event = no_command && (
        (barrier_state == BARRIER_IDLE      && (is_load_ack || is_done)) ||
        (barrier_state == BARRIER_LOADING   && ((is_load_ack && !load_ack_matches) || (!is_load_ack && is_done))) ||
        (barrier_state == BARRIER_WAIT_DONE && ((is_done && !done_matches) || (!is_done && is_load_ack))));

    assign first_failure = !error_load_bad && !error_node_fail;   // FAIL_SRC: a frame loss has no single source

    // ---------------- FSM: barrier ----------------
    //! Next-state logic: stay by default; reset has priority, then leaving
    //! BARRIER_RESET, then commands (abort > watchdog > arm > start), then the
    //! per-state transitions
    always_comb begin : barrier_next_state_logic
        barrier_next_state = barrier_state;
        if (i_rst) begin
            barrier_next_state = BARRIER_RESET;
        end else if (barrier_in_reset) begin
            barrier_next_state = BARRIER_IDLE;                 // leave reset once rst is low
        end else if (command_abort) begin
            barrier_next_state = BARRIER_IDLE;
        end else if (watchdog_expired) begin
            barrier_next_state = BARRIER_IDLE;                 // give control back to software
        end else if (command_arm) begin
            if (config_node_count == 0) barrier_next_state = BARRIER_IDLE;   // nothing to load
            else                        barrier_next_state = BARRIER_LOADING;
        end else if (command_start) begin
            if (start_accepted) begin
                if (config_timestep_count == 0) barrier_next_state = BARRIER_IDLE;   // empty run
                else                            barrier_next_state = BARRIER_SEND_TICK;
            end
        end else begin
            case (barrier_state)
                BARRIER_IDLE: ;
                BARRIER_LOADING:
                    if (load_ack_failed || load_complete) barrier_next_state = BARRIER_IDLE;
                BARRIER_SEND_TICK:
                    if (i_tick_ready) barrier_next_state = BARRIER_WAIT_DONE;
                BARRIER_WAIT_DONE: begin
                    if (done_failed || frame_loss || run_complete) barrier_next_state = BARRIER_IDLE;
                    else if (timestep_complete && config_step_mode) barrier_next_state = BARRIER_PAUSED;
                    else if (timestep_complete)                     barrier_next_state = BARRIER_SEND_TICK;
                end
                BARRIER_PAUSED:
                    if (command_continue) barrier_next_state = BARRIER_SEND_TICK;
                default: barrier_next_state = BARRIER_RESET;   // self-healing (flagged err_unexpected)
            endcase
        end
    end

    //! Barrier FSM state register
    always_ff @(posedge i_clk) begin : barrier_state_register
        barrier_state <= barrier_next_state;
    end

    //! Remember an illegal encoding for one cycle, so the BARRIER_RESET it
    //! leads to can still report err_unexpected (pure state pipeline, no reset)
    always_ff @(posedge i_clk) begin : illegal_state_tracker
        illegal_state_seen <= illegal_state;
    end

    // ---------------- State outputs: software configuration registers ----------------
    //! JOB_ID, NODES_IN_JOB, NUM_TIMESTEPS, TIMEOUT, CTRL.step_mode, IRQ_EN
    always_ff @(posedge i_clk) begin : configuration_registers
        if (barrier_in_reset) begin
            config_job_id         <= '0;
            config_node_count     <= '0;
            config_timestep_count <= '0;
            config_timeout_cycles <= '0;
            config_step_mode      <= 1'b0;
            config_frame_check_off <= 1'b0;
            config_irq_enable     <= '0;
        end else if (register_write_pulse) begin
            case (register_write_index)
                REG_CTRL: if (register_write_strobe[1]) begin
                    config_step_mode       <= register_write_data[8];
                    config_frame_check_off <= register_write_data[9];
                end
                REG_JOB_ID:        config_job_id         <= register_write_data;
                REG_NODES_IN_JOB:  config_node_count     <= register_write_data;
                REG_NUM_TIMESTEPS: config_timestep_count <= register_write_data;
                REG_TIMEOUT:       config_timeout_cycles <= register_write_data;
                REG_IRQ_EN:        config_irq_enable     <= register_write_data[2:0];
                default: ;
            endcase
        end
    end

    // ---------------- State outputs: job / run parameters ----------------
    //! Latch job and node count at arm, timestep count at an accepted start
    always_ff @(posedge i_clk) begin : active_job_parameters
        if (barrier_in_reset) begin
            active_job_id         <= '0;
            active_node_count     <= '0;
            active_timestep_count <= '0;
        end else begin
            if (arm_accepted) begin
                active_job_id     <= config_job_id;
                active_node_count <= config_node_count;
            end
            if (start_accepted) active_timestep_count <= config_timestep_count;
        end
    end

    // ---------------- State outputs: barrier progress ----------------
    //! STATUS.loaded and STATUS.finished
    always_ff @(posedge i_clk) begin : load_and_run_flags
        if (barrier_in_reset) begin
            weights_loaded <= 1'b0;
            run_finished   <= 1'b0;
        end else begin
            if (arm_accepted) begin
                weights_loaded <= (config_node_count == 0);
                run_finished   <= 1'b0;
            end
            if (load_complete)  weights_loaded <= 1'b1;
            if (start_accepted) run_finished   <= (config_timestep_count == 0);
            if (run_complete)   run_finished   <= 1'b1;
        end
    end

    //! LOAD_ACKS, DONE_COUNT, CUR_T, RUN_CYCLES
    always_ff @(posedge i_clk) begin : barrier_counters
        if (barrier_in_reset) begin
            load_ack_count   <= '0;
            done_count       <= '0;
            current_timestep <= '0;
            run_cycle_count  <= '0;
        end else begin
            if (arm_accepted)      load_ack_count <= '0;
            if (load_ack_accepted) load_ack_count <= load_ack_count + 1;
            if (tick_accepted)     done_count     <= '0;
            if (done_accepted)     done_count     <= done_count + 1;
            if (start_accepted)    current_timestep <= '0;
            if (timestep_complete && !frame_loss) current_timestep <= current_timestep + 1;
            if (barrier_running)   run_cycle_count  <= run_cycle_count + 1;
            if (start_accepted)    run_cycle_count  <= '0;
        end
    end

    //! Which nodes already answered this load / timestep (duplicates are not counted)
    always_ff @(posedge i_clk) begin : answered_nodes
        if (barrier_in_reset) begin
            node_answered <= '0;
        end else begin
            if (arm_accepted || tick_accepted)     node_answered <= '0;
            if (load_ack_accepted || done_accepted) node_answered[i_event_source_node] <= 1'b1;
        end
    end

    //! Lost-frame check sums: cleared at start; at every TICK the announced deliveries
    //! become the expectation of the next timestep; FRAME_CHECK holds the last check
    always_ff @(posedge i_clk) begin : frame_check_counters
        if (barrier_in_reset) begin
            spike_frames_announced <= '0;
            spike_frames_expected  <= '0;
            spike_frames_received  <= '0;
            out_frames_sent        <= '0;
            out_frames_delivered   <= '0;
            checked_spike_expected <= '0;
            checked_spike_received <= '0;
        end else begin
            if (start_accepted) begin
                spike_frames_announced <= '0;
                spike_frames_expected  <= '0;
                spike_frames_received  <= '0;
                out_frames_sent        <= '0;
                out_frames_delivered   <= '0;
            end else begin
                if (tick_accepted) begin
                    spike_frames_expected  <= spike_frames_announced;
                    spike_frames_announced <= '0;
                    spike_frames_received  <= '0;
                end
                if (done_accepted) begin
                    spike_frames_announced <= spike_frames_announced + event_deliveries;
                    spike_frames_received  <= received_total;
                    out_frames_sent        <= out_sent_total;
                end
                if (i_host_out_frame_pulse && barrier_running) out_frames_delivered <= out_frames_delivered + 16'd1;
            end
            if (timestep_complete && current_timestep != 0) begin
                checked_spike_expected <= spike_frames_expected;
                checked_spike_received <= received_total;
            end
        end
    end

    //! LAST_SRC (every event) and FAIL_SRC (first reported failure)
    always_ff @(posedge i_clk) begin : source_nodes
        if (barrier_in_reset) begin
            last_source_node   <= '0;
            failed_source_node <= '0;
        end else begin
            if (i_event_valid) last_source_node <= i_event_source_node;
            if ((load_ack_failed || done_failed) && first_failure) failed_source_node <= i_event_source_node;
        end
    end

    // ---------------- State outputs: error flags ----------------
    //! STATUS[12:8]: sticky, write 1 to clear; a new error in the same cycle wins;
    //! cleared in BARRIER_RESET (err_unexpected kept if an illegal encoding led there)
    always_ff @(posedge i_clk) begin : error_flags
        if (barrier_in_reset) begin
            error_start_early <= 1'b0;
            error_timeout     <= 1'b0;
            error_unexpected  <= illegal_state_seen;   // self-healing reset still reports the upset
            error_node_fail   <= 1'b0;
            error_load_bad    <= 1'b0;
            error_frame_loss  <= 1'b0;
        end else begin
            if (register_write_pulse && register_write_index == REG_STATUS && register_write_strobe[1]) begin
                if (register_write_data[8])  error_start_early <= 1'b0;
                if (register_write_data[9])  error_timeout     <= 1'b0;
                if (register_write_data[10]) error_unexpected  <= 1'b0;
                if (register_write_data[11]) error_node_fail   <= 1'b0;
                if (register_write_data[12]) error_load_bad    <= 1'b0;
                if (register_write_data[13]) error_frame_loss  <= 1'b0;
            end
            if (start_refused)                     error_start_early <= 1'b1;
            if (!command_abort && watchdog_expired) error_timeout     <= 1'b1;
            if ((arm_accepted && barrier_running) || unexpected_event || (no_command && illegal_state))
                                                   error_unexpected  <= 1'b1;
            if (done_failed)                       error_node_fail   <= 1'b1;
            if (load_ack_failed)                   error_load_bad    <= 1'b1;
            if (frame_loss)                        error_frame_loss  <= 1'b1;
        end
    end

    // ---------------- State outputs: register read mux ----------------
    //! Read data for the AXI4-Lite slave (combinational, captured on AR)
    always_comb begin : register_read_mux
        case (register_read_index)
            REG_CTRL:          register_read_data = {22'd0, config_frame_check_off, config_step_mode, 8'd0};
            REG_JOB_ID:        register_read_data = config_job_id;
            REG_NODES_IN_JOB:  register_read_data = config_node_count;
            REG_NUM_TIMESTEPS: register_read_data = config_timestep_count;
            REG_TIMEOUT:       register_read_data = config_timeout_cycles;
            REG_STATUS:        register_read_data = {18'd0, error_frame_loss, error_load_bad, error_node_fail, error_unexpected,
                                                     error_timeout, error_start_early, 3'd0,
                                                     (barrier_state == BARRIER_PAUSED), run_finished,
                                                     barrier_running, weights_loaded,
                                                     (barrier_state == BARRIER_LOADING)};
            REG_CUR_T:         register_read_data = current_timestep;
            REG_LOAD_ACKS:     register_read_data = load_ack_count;
            REG_DONE_COUNT:    register_read_data = done_count;
            REG_RUN_CYCLES:    register_read_data = run_cycle_count;
            REG_IRQ_EN:        register_read_data = {29'd0, config_irq_enable};
            REG_LAST_SRC:      register_read_data = {24'd0, last_source_node};
            REG_FAIL_SRC:      register_read_data = {24'd0, failed_source_node};
            REG_FRAME_CHECK:   register_read_data = {checked_spike_received, checked_spike_expected};
            REG_OUT_FRAMES:    register_read_data = {out_frames_delivered, out_frames_sent};
            default:           register_read_data = '0;
        endcase
    end

    // ---------------- Outputs ----------------
    //! Output registers: tick_valid follows the next state (= decode of the
    //! current state), irq one cycle after its sources
    always_ff @(posedge i_clk) begin : output_registers
        if (barrier_in_reset) begin
            tick_valid_reg <= 1'b0;
            irq_reg        <= 1'b0;
        end else begin
            tick_valid_reg <= (barrier_next_state == BARRIER_SEND_TICK);
            irq_reg        <= (config_irq_enable[0] & run_finished) |
                              (config_irq_enable[1] & (error_start_early | error_timeout | error_unexpected |
                                                       error_node_fail | error_load_bad | error_frame_loss)) |
                              (config_irq_enable[2] & (barrier_state == BARRIER_PAUSED));
        end
    end

    // ---------------- Final assigns ----------------
    assign o_tick_valid           = tick_valid_reg;
    assign o_tick_job_id          = active_job_id;       // flip-flop
    assign o_tick_timestep        = current_timestep;    // flip-flop
    assign o_irq                  = irq_reg;
    assign o_watchdog_event_pulse = watchdog_expired;    // registered inside snn_progress_watchdog
endmodule
