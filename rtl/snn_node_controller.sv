// ---------------------------------------------------------------------------
// snn_node_controller - the per-FPGA protocol engine (one per node, sys_clk)
// ---------------------------------------------------------------------------
//! Per-FPGA protocol engine. Sits on the router's local port and handles
//! everything addressed to this FPGA, IN ARRIVAL ORDER (the barrier's
//! correctness depends on that order):
//!
//! - PKT_SPIKE -> neuron core spike input (whole frame, header included)
//! - PKT_OUT   -> host port (master only; dropped on daughters)
//! - PKT_WR    -> weight memory write port: beat 1 = byte address, then data
//! - PKT_CTRL  -> executed here (ENUM, ENUM_DONE, SET_NUM, JOB_ASSIGN,
//!                JOB_RELEASE, LOAD_END, TICK, TOPO_CHANGE; LOAD_ACK / DONE
//!                are handed to the barrier controller on the master)
//!
//! Four two-process FSMs, each with a progress watchdog and a defined
//! recovery. Reset is fully synchronous and is a state: while rst is high
//! every FSM sits in its <FSM>_RESET state (encoding 0 for all four), where
//! the registers it owns are cleared; one clock after rst falls it moves to
//! its idle state. Every illegal encoding returns to the RESET state (which
//! clears that FSM's registers) and then to idle. Register ownership:
//!   RX FSM    : control capture, owed terminators, load error, weight
//!               address, job / barrier event outputs, drop counter
//!   TX FSM    : control reply queue, TX discard flags
//!   Tick FSM  : timestep bookkeeping, core tick outputs, overrun counter
//!   Enum. FSM : identity / enumeration outputs, auto-enumeration timing,
//!               TOPO_CHANGE request (daughters run it too: RESET -> NO_LINK)
//!
//! RX FSM (rx_state): RX_RESET -> RX_EXPECT_HEADER (idle);
//!   RX_EXPECT_HEADER -> RX_TO_CORE / RX_TO_HOST / RX_WEIGHT_ADDR -> RX_WEIGHT_DATA
//!                    -> RX_CTRL_PAYLOAD -> RX_CTRL_EXECUTE / RX_DROP_FRAME
//!   RX_CORE_TERMINATOR / RX_HOST_TERMINATOR deliver an owed terminator first.
//!   Watchdog (WATCHDOG_CYCLES without progress in any non-idle state):
//!   - RX_TO_CORE / RX_TO_HOST : consumer stuck -> drop the rest of the frame,
//!                               owe the consumer a terminator
//!   - RX_WEIGHT_DATA          : memory stuck -> drop the rest, mark the load bad
//!   - RX_CTRL_EXECUTE         : LOAD_END never sees weight_memory_idle ->
//!                               LOAD_ACK with the error flag
//!   - others                  : input starved -> back to RX_EXPECT_HEADER
//!   Frames arriving with tuser = 1 (aborted upstream) are abandoned cleanly.
//!
//! TX FSM (tx_state): TX_RESET -> TX_IDLE (idle); TX_IDLE -> TX_CTRL_REPLY / TX_CORE_FRAME / TX_HOST_FRAME
//!   -> TX_IDLE (+ TX_TERMINATOR). Merges control replies (highest priority),
//!   core spikes and host DMA. Watchdog: core or host stalls MID-FRAME ->
//!   TX_TERMINATOR sends a terminator (tlast = 1, tuser = 1) to the router and
//!   the rest of that frame is discarded when it eventually arrives.
//!
//! Tick FSM (tick_state): TICK_RESET -> TICK_IDLE (idle); TICK_IDLE -> TICK_RUNNING (core working)
//!   -> TICK_SEND_DONE (DONE being queued) -> TICK_IDLE.
//!   Watchdog TICK_WATCHDOG_CYCLES: the core never raises core_tick_done ->
//!   DONE is sent with the error flag so the master knows which FPGA failed.
//!
//! Enumeration protocol (master anywhere in the chain, see snn_pkg "Chain
//! layout"): the master sends ENUM(side A, position 1) out of link A; each
//! daughter records {side, position}, takes the provisional ID NODE_PENDING
//! and forwards ENUM(position+1); the last board of the side answers
//! ENUM_DONE(side, count). The master then enumerates side B the same way,
//! and finally broadcasts SET_NUM(side_a_count, side_b_count). Every node
//! derives num_nodes and its final ID (node_id_at) from it, so IDs are
//! sorted by distance from the master and alternate between the sides.
//! A side whose link is down is skipped (count 0).
//!
//! Enumeration FSM (enumeration_state, master only past NO_LINK):
//!   ENUMERATION_RESET -> ENUMERATION_NO_LINK (idle) -> ENUMERATION_DELAY -> ENUMERATION_KICK -> ENUMERATION_WAIT -> ENUMERATION_COMPLETE.
//!   Watchdog ENUMERATION_WATCHDOG_CYCLES on ENUMERATION_WAIT: ENUM_DONE never
//!   came back -> retry. Re-enumerates automatically when a link goes up/down
//!   or a daughter reports TOPO_CHANGE; enumeration_start forces it.
//!
//! Control reply queue: CTRL_QUEUE_DEPTH entries of {header, payload}
//! (1 or 2 beats). One push per cycle, priority: RX execute > DONE >
//! TOPO_CHANGE > barrier TICK. An impossible count (upset) self-heals by
//! emptying the queue (reported on watchdog_events[4]).
//!
//! Barrier ordering rule: DONE(t) is queued only after core_tick_done, which
//! the core raises only AFTER the tlast handshake of its last frame for t.
//! Core spikes pass straight through to the router, so DONE(t) always
//! follows every spike of t.
//! Lost-frame check (counted frames, see snn_pkg FLAG_COUNTED / DONE_COUNT_*):
//! the TX merge sets FLAG_COUNTED on the header of every PKT_SPIKE / PKT_OUT
//! frame the core sends (and clears it on host DMA frames). Each node counts the
//! counted frames it STARTS sending in a timestep (unicast / broadcast spikes,
//! outputs) and the counted spike frames delivered COMPLETE to its core between
//! two TICKs, and reports them in DONE payload beat 2. The master compares sent
//! with received (snn_barrier_master), so a frame lost whole on a link, or cut
//! anywhere on the way, stops the run instead of silently changing the result.
//! Only nodes that own a job count received spike frames. The master also reports
//! every counted PKT_OUT frame delivered complete to the host (host_out_frame_pulse).
//! Neuron-core contract: core_in must always eventually accept; frames ending
//! with core_in_tuser = 1 are aborted and must be discarded.
`timescale 1ns/1ps
module snn_node_controller import snn_pkg::*; #(
    parameter bit IS_MASTER                     = 1'b0,     //! 1 = master FPGA (enumerates, talks to the barrier and the host)
    parameter int AUTO_ENUMERATION_DELAY_CYCLES = 1000,     //! master: cycles a link must be up before enumeration starts
    parameter int WATCHDOG_CYCLES               = 4096,     //! RX / TX stream watchdog limit (cycles without progress)
    parameter int TICK_WATCHDOG_CYCLES          = 1 << 20,  //! cycles the core may take for one timestep
    parameter int ENUMERATION_WATCHDOG_CYCLES   = 1 << 16   //! master: cycles to wait for ENUM_DONE before retrying
)(
    // ---------------- I/O ----------------
    input  logic        i_clk,                                //! system clock
    input  logic        i_rst,                                //! synchronous reset, active high
    input  logic [1:0]  i_link_up,                            //! link status: [0] = link A, [1] = link B

    // router local port, receive side (AXI-Stream)
    input  logic [63:0] i_rx_tdata,                           //! frame beat from the router
    input  logic        i_rx_tlast,                           //! last beat of the frame
    input  logic        i_rx_tuser,                           //! 1 = frame aborted upstream (terminator beat)
    input  logic [1:0]  i_rx_source_port,                     //! port the frame arrived on (PORT_LOCAL / PORT_A / PORT_B)
    input  logic        i_rx_tvalid,                          //! beat valid
    output logic        o_rx_tready,                          //! beat accepted (combinational, follows the consumer)
    // router local port, transmit side (AXI-Stream)
    output logic [63:0] o_tx_tdata,                           //! frame beat to the router
    output logic        o_tx_tlast,                           //! last beat of the frame
    output logic        o_tx_tuser,                           //! 1 = terminator of an aborted frame
    output logic        o_tx_tvalid,                          //! beat valid (combinational, follows the selected source)
    input  logic        i_tx_tready,                          //! router accepts the beat

    // identity (-> router, -> snn_node_config_regs)
    output logic [7:0]  o_node_id,                            //! this FPGA's node ID (master = 0, daughter = 8'hFF until enumerated)
    output logic        o_node_id_valid,                      //! node_id has been assigned
    output logic [7:0]  o_num_nodes,                          //! number of FPGAs in the chain (from SET_NUM)
    output logic [7:0]  o_side_a_count,                       //! boards on the master's link A side (from SET_NUM)
    output logic [7:0]  o_side_b_count,                       //! boards on the master's link B side (from SET_NUM)
    output logic [1:0]  o_upstream_port,                      //! port towards the master (PORT_NONE on the master)
    output logic [1:0]  o_downstream_port,                    //! port away from the master (PORT_NONE at a chain end and on the master)
    output logic        o_enumeration_done,                   //! enumeration complete (SET_NUM received)
    input  logic        i_enumeration_start,                  //! master: force a (re-)enumeration
    output logic        o_enumeration_write_pulse,            //! 1-cycle pulse: identity changed, write it to the config registers
    output logic [7:0]  o_enumeration_write_node_id,          //! node ID to write with enumeration_write_pulse
    output logic [7:0]  o_enumeration_write_num_nodes,        //! node count to write with enumeration_write_pulse

    // job ownership (<-> snn_node_config_regs)
    input  logic [31:0] i_cfg_job_id,                         //! job currently owning this FPGA (0 = free)
    output logic        o_job_write_pulse,                    //! 1-cycle pulse: write the job assignment below
    output logic [31:0] o_job_write_id,                       //! job ID to write (0 = release)
    output logic [31:0] o_job_write_neurons,                  //! neurons assigned to the job
    output logic [31:0] o_job_write_synapses,                 //! synapses assigned to the job

    // neuron core
    output logic [63:0] o_core_in_tdata,                      //! spike frame beat to the core
    output logic        o_core_in_tlast,                      //! last beat of the frame
    output logic        o_core_in_tuser,                      //! 1 = terminator: discard the frame
    output logic        o_core_in_tvalid,                     //! beat valid (combinational, follows the router)
    input  logic        i_core_in_tready,                     //! core accepts the beat
    input  logic [63:0] i_core_out_tdata,                     //! spike frame beat from the core
    input  logic        i_core_out_tlast,                     //! last beat of the frame
    input  logic        i_core_out_tvalid,                    //! beat valid
    output logic        o_core_out_tready,                    //! beat accepted (combinational, follows the router)
    output logic        o_core_tick_pulse,                    //! 1-cycle pulse: start timestep core_tick_timestep
    output logic [31:0] o_core_tick_timestep,                 //! timestep to compute
    input  logic        i_core_tick_done,                     //! core finished the timestep (after its last frame's tlast)
    output logic        o_mid_timestep,                       //! a timestep is in progress (until its DONE is queued)

    // weight memory write port
    output logic        o_weight_write_valid,                 //! write valid (combinational, follows the router)
    output logic [63:0] o_weight_write_addr,                  //! write byte address
    output logic [63:0] o_weight_write_data,                  //! write data
    input  logic        i_weight_write_ready,                 //! memory accepts the write
    input  logic        i_weight_memory_idle,                 //! all accepted writes are complete

    // host port (master only, tie off on daughters)
    input  logic [63:0] i_host_in_tdata,                      //! host DMA frame beat to the network
    input  logic        i_host_in_tlast,                      //! last beat of the frame
    input  logic        i_host_in_tvalid,                     //! beat valid
    output logic        o_host_in_tready,                     //! beat accepted (combinational, follows the router)
    output logic [63:0] o_host_out_tdata,                     //! PKT_OUT frame beat to the host
    output logic        o_host_out_tlast,                     //! last beat of the frame
    output logic        o_host_out_tuser,                     //! 1 = terminator: discard the frame
    output logic        o_host_out_tvalid,                    //! beat valid (combinational, follows the router)
    input  logic        i_host_out_tready,                    //! host accepts the beat

    // barrier controller (master only)
    input  logic        i_barrier_tick_valid,                 //! barrier asks for a TICK broadcast
    output logic        o_barrier_tick_ready,                 //! TICK queued (combinational, same-cycle handshake)
    input  logic [31:0] i_barrier_tick_job_id,                //! job of the TICK
    input  logic [31:0] i_barrier_tick_timestep,              //! timestep of the TICK
    output logic        o_barrier_event_valid,                //! 1-cycle pulse: LOAD_ACK or DONE received
    output logic [7:0]  o_barrier_event_opcode,               //! OP_LOAD_ACK or OP_DONE
    output logic [7:0]  o_barrier_event_source_node,          //! node ID that sent it
    output logic        o_barrier_event_error,                //! error flag of the message
    output logic [31:0] o_barrier_event_job_id,               //! job ID of the message
    output logic [31:0] o_barrier_event_value,                //! value (timestep for DONE)
    output logic [63:0] o_barrier_event_frame_counts,         //! DONE: frame counts (payload beat 2, snn_pkg DONE_COUNT_*)
    output logic        o_host_out_frame_pulse,               //! master: 1-cycle pulse, a counted PKT_OUT frame reached the host complete

    // status
    output logic [15:0] o_rx_drop_count,                      //! frames dropped (unknown type, stray terminator, aborted control), saturating
    output logic [15:0] o_tick_overrun_count,                 //! TICKs received before the previous DONE, saturating
    output logic [4:0]  o_watchdog_events                     //! event pulses: {queue_heal, enumeration_retry, tick, tx, rx}
);
    // ---------------- Signals ----------------
    // FSM types
    typedef enum logic [3:0] {
        RX_RESET,                                           //! held while rst is high, clears RX-owned registers (encoding 0)
        RX_EXPECT_HEADER,                                   //! waiting for a frame header (idle)
        RX_TO_CORE,                                         //! copying a spike frame to the core
        RX_TO_HOST,                                         //! copying a PKT_OUT frame to the host
        RX_DROP_FRAME,                                      //! discarding the rest of a frame
        RX_WEIGHT_ADDR,                                     //! weight frame: expecting the byte address beat
        RX_WEIGHT_DATA,                                     //! weight frame: writing data beats to memory
        RX_CTRL_PAYLOAD,                                    //! control frame: capturing payload beats
        RX_CTRL_EXECUTE,                                    //! control frame: executing (may wait for queue / memory)
        RX_CORE_TERMINATOR,                                 //! delivering an owed terminator to the core
        RX_HOST_TERMINATOR                                  //! delivering an owed terminator to the host
    } rx_state_e;                                           //! RX FSM states
    typedef enum logic [2:0] {
        TX_RESET,                                           //! held while rst is high, clears TX-owned registers (encoding 0)
        TX_IDLE,                                            //! choosing the next source (idle)
        TX_CTRL_REPLY,                                      //! sending a control reply from the queue
        TX_CORE_FRAME,                                      //! forwarding a core spike frame
        TX_HOST_FRAME,                                      //! forwarding a host DMA frame
        TX_TERMINATOR                                       //! sending a terminator for a stalled frame
    } tx_state_e;                                           //! TX merge FSM states
    typedef enum logic [2:0] {
        TICK_RESET,                                         //! held while rst is high, clears tick-owned registers (encoding 0)
        TICK_IDLE,                                          //! no timestep in progress (idle)
        TICK_RUNNING,                                       //! core computing the timestep
        TICK_SEND_DONE                                      //! queueing DONE (with or without error)
    } tick_state_e;                                         //! timestep FSM states
    typedef enum logic [2:0] {
        ENUMERATION_RESET,                                  //! held while rst is high, clears identity / enumeration registers (encoding 0)
        ENUMERATION_NO_LINK,                                //! no link up, nothing to enumerate (idle)
        ENUMERATION_DELAY,                                  //! link up, waiting AUTO_ENUMERATION_DELAY_CYCLES
        ENUMERATION_KICK,                                   //! asking the RX FSM to run ENUM_START
        ENUMERATION_WAIT,                                   //! waiting for SET_NUM (enumeration_done)
        ENUMERATION_COMPLETE                                //! enumerated, watching for link / topology changes
    } enumeration_state_e;                                  //! master enumeration FSM states

    (* fsm_safe_state = "reset_state" *)
    rx_state_e          rx_state = RX_RESET;                //! RX FSM current state (starts in reset)
    rx_state_e          rx_next_state;                      //! RX FSM next state (combinational)
    (* fsm_safe_state = "reset_state" *)
    tx_state_e          tx_state = TX_RESET;                //! TX FSM current state (starts in reset)
    tx_state_e          tx_next_state;                      //! TX FSM next state (combinational)
    (* fsm_safe_state = "reset_state" *)
    tick_state_e        tick_state = TICK_RESET;            //! tick FSM current state (starts in reset)
    tick_state_e        tick_next_state;                    //! tick FSM next state (combinational)
    (* fsm_safe_state = "reset_state" *)
    enumeration_state_e enumeration_state = ENUMERATION_RESET;  //! enumeration FSM current state (starts in reset)
    enumeration_state_e enumeration_next_state;             //! enumeration FSM next state (combinational)
    logic               rx_in_reset;                        //! RX FSM is in RX_RESET: clear the RX-owned registers
    logic               tx_in_reset;                        //! TX FSM is in TX_RESET: clear the reply queue and discard flags
    logic               tick_in_reset;                      //! tick FSM is in TICK_RESET: clear the timestep registers
    logic               enumeration_in_reset;               //! enumeration FSM is in ENUMERATION_RESET: clear identity / enumeration registers

    // control reply queue
    localparam int CTRL_QUEUE_DEPTH = 4;                    //! control reply queue entries
    logic [63:0] ctrl_queue_header  [CTRL_QUEUE_DEPTH];     //! queued reply headers
    logic [63:0] ctrl_queue_payload [CTRL_QUEUE_DEPTH];     //! queued reply payload beat 1 (used when header len >= 1)
    logic [63:0] ctrl_queue_payload2 [CTRL_QUEUE_DEPTH];    //! queued reply payload beat 2 (used when header len == 2)
    logic [2:0]  ctrl_queue_count;                          //! entries in the queue
    logic [1:0]  ctrl_queue_write_ptr;                      //! next entry to write
    logic [1:0]  ctrl_queue_read_ptr;                       //! entry being sent
    logic [1:0]  ctrl_queue_beat;                           //! beat of the head entry to send: 0 = header, 1 / 2 = payload
    logic        ctrl_queue_has_space;                      //! queue can take a push
    logic        ctrl_queue_corrupt;                        //! count beyond depth (only after an upset): self-heal
    snn_hdr_t    ctrl_queue_head_header;                    //! header of the head entry
    logic        ctrl_reply_valid;                          //! a reply beat is available
    logic [63:0] ctrl_reply_data;                           //! current reply beat (header or payload)
    logic        ctrl_reply_last;                           //! current reply beat is the last of its frame
    logic        ctrl_reply_beat_sent;                      //! a reply beat was accepted by the router

    // queue push sources (one push per cycle)
    logic        execute_push;                              //! RX execute wants to push a reply
    logic [63:0] execute_push_header;                       //! reply header from RX execute
    logic [63:0] execute_push_payload;                      //! reply payload from RX execute
    logic        execute_push_accepted;                     //! RX execute push taken this cycle
    logic        done_push;                                 //! tick FSM wants to push DONE
    logic        done_push_accepted;                        //! DONE push taken this cycle
    logic        topology_push;                             //! daughter wants to push TOPO_CHANGE
    logic        topology_push_accepted;                    //! TOPO_CHANGE push taken this cycle
    logic        barrier_tick_push;                         //! master: barrier wants to push a TICK
    logic        queue_push;                                //! push into the queue this cycle
    logic [63:0] queue_push_header;                         //! header of the pushed entry
    logic [63:0] queue_push_payload;                        //! payload of the pushed entry
    logic [63:0] queue_push_payload2;                       //! second payload beat of the pushed entry (DONE frame counts)

    // timestep bookkeeping
    logic        tick_error;                                //! the current timestep ended by the watchdog
    logic [31:0] current_job_id;                            //! job of the current timestep
    logic [31:0] current_timestep;                          //! current timestep number
    logic        tick_start;                                //! a TICK for our job was executed this cycle
    logic        topology_change_pending;                   //! daughter: TOPO_CHANGE still to be queued
    logic        topology_change_seen;                      //! master: TOPO_CHANGE executed this cycle

    // lost-frame check counters (16 bits, wrapping; DONE payload beat 2)
    logic        tx_first_beat;                             //! the next core / host beat sent is a frame header
    snn_hdr_t    core_out_header;                           //! core_out_tdata viewed as a header
    logic        core_header_sent;                          //! the header of a core frame is sent this cycle
    logic [15:0] sent_unicast_frames;                       //! unicast PKT_SPIKE frames the core started in this timestep
    logic [15:0] sent_broadcast_frames;                     //! broadcast PKT_SPIKE frames the core started in this timestep
    logic [15:0] sent_output_frames;                        //! PKT_OUT frames the core started in this timestep
    logic        rx_frame_counted;                          //! the spike / output frame being delivered is a counted frame
    logic        rx_counted_spike_done;                     //! a counted spike frame reached the core complete this cycle
    logic [15:0] received_spike_frames;                     //! counted spike frames received since the last TICK
    logic [15:0] reported_spike_frames;                     //! received_spike_frames captured at the last TICK (goes into DONE)
    logic        host_out_frame_pulse_reg;                  //! output register for host_out_frame_pulse

    // TX merge
    logic        discard_core_frame;                        //! dropping the rest of an aborted core frame
    logic        discard_host_frame;                        //! dropping the rest of an aborted host frame
    logic        host_in_valid_master;                      //! host_in_tvalid, masked on daughters
    logic        tx_beat_sent;                              //! tx handshake this cycle

    // RX
    snn_hdr_t    rx_header;                                 //! rx_tdata viewed as a header
    snn_hdr_t    ctrl_header;                               //! header of the control message being handled
    logic [1:0]  ctrl_source_port;                          //! port the control message arrived on
    logic [7:0]  ctrl_opcode;                               //! opcode of the control message
    logic [63:0] ctrl_payload_word0;                        //! control payload beat 0
    logic [63:0] ctrl_payload_word1;                        //! control payload beat 1
    logic [7:0]  ctrl_payload_index;                        //! next control payload beat index
    logic [1:0]  other_link_port;                           //! the link the control message did NOT arrive on
    logic        core_owed_terminator;                      //! the core got a partial frame and is owed a terminator
    logic        host_owed_terminator;                      //! the host got a partial frame and is owed a terminator
    logic        load_error;                                //! a weight write of the current load went wrong
    logic        load_ack_forced;                           //! LOAD_END timed out: acknowledge now, with error
    logic        enumeration_request;                       //! master: enumeration FSM asks for ENUM_START
    logic        enumeration_request_taken;                 //! RX FSM takes the request this cycle
    logic        execute_waiting;                           //! LOAD_END waits for the weight memory
    logic        execute_done;                              //! control message completes this cycle
    logic        rx_beat_taken;                             //! rx handshake this cycle
    logic        core_terminator_sent;                      //! owed core terminator accepted
    logic        host_terminator_sent;                      //! owed host terminator accepted

    // watchdogs and enumeration
    logic        rx_watchdog_expired;                       //! RX watchdog pulse
    logic        tx_watchdog_expired;                       //! TX watchdog pulse
    logic        tick_watchdog_expired;                     //! tick watchdog pulse
    logic        enumeration_watchdog_expired;              //! enumeration watchdog pulse
    logic [31:0] auto_enumeration_count;                    //! cycles spent in ENUMERATION_DELAY
    logic        enumeration_side;                          //! daughter: side of the master this node is on (from ENUM)
    logic [7:0]  enumeration_position;                      //! daughter: position on that side, 1 = next to the master (0 = never enumerated)
    logic [7:0]  found_side_a_count;                        //! master: boards found on side A in the running enumeration
    logic        message_side;                              //! side field of the ENUM / ENUM_DONE being executed
    logic [7:0]  message_position;                          //! position / count field of the ENUM / ENUM_DONE being executed
    logic [7:0]  set_num_side_a_count;                      //! side A count of the SET_NUM being executed
    logic [7:0]  set_num_side_b_count;                      //! side B count of the SET_NUM being executed
    logic [7:0]  set_num_node_id;                           //! this node's ID derived from that SET_NUM
    logic [1:0]  link_up_previous;                          //! link_up one cycle ago (change detection)

    // output registers
    logic [7:0]  node_id_reg;                               //! output register for node_id
    logic        node_id_valid_reg;                         //! output register for node_id_valid
    logic [7:0]  num_nodes_reg;                             //! output register for num_nodes
    logic [7:0]  side_a_count_reg;                          //! output register for side_a_count
    logic [7:0]  side_b_count_reg;                          //! output register for side_b_count
    logic [1:0]  upstream_port_reg;                         //! output register for upstream_port
    logic [1:0]  downstream_port_reg;                       //! output register for downstream_port
    logic        enumeration_done_reg;                      //! output register for enumeration_done
    logic        enumeration_write_pulse_reg;               //! output register for enumeration_write_pulse
    logic [7:0]  enumeration_write_node_id_reg;             //! output register for enumeration_write_node_id
    logic [7:0]  enumeration_write_num_nodes_reg;           //! output register for enumeration_write_num_nodes
    logic        job_write_pulse_reg;                       //! output register for job_write_pulse
    logic [31:0] job_write_id_reg;                          //! output register for job_write_id
    logic [31:0] job_write_neurons_reg;                     //! output register for job_write_neurons
    logic [31:0] job_write_synapses_reg;                    //! output register for job_write_synapses
    logic        core_tick_pulse_reg;                       //! output register for core_tick_pulse
    logic [31:0] core_tick_timestep_reg;                    //! output register for core_tick_timestep
    logic        mid_timestep_reg;                          //! output register for mid_timestep
    logic [63:0] weight_write_addr_reg;                     //! output register for weight_write_addr
    logic        barrier_event_valid_reg;                   //! output register for barrier_event_valid
    logic [7:0]  barrier_event_opcode_reg;                  //! output register for barrier_event_opcode
    logic [7:0]  barrier_event_source_node_reg;             //! output register for barrier_event_source_node
    logic        barrier_event_error_reg;                   //! output register for barrier_event_error
    logic [31:0] barrier_event_job_id_reg;                  //! output register for barrier_event_job_id
    logic [31:0] barrier_event_value_reg;                   //! output register for barrier_event_value
    logic [63:0] barrier_event_frame_counts_reg;            //! output register for barrier_event_frame_counts
    logic [15:0] rx_drop_count_reg;                         //! output register for rx_drop_count
    logic [15:0] tick_overrun_count_reg;                    //! output register for tick_overrun_count

    // ---------------- Assigns ----------------
    // FSM reset states
    assign rx_in_reset            = (rx_state == RX_RESET);
    assign tx_in_reset            = (tx_state == TX_RESET);
    assign tick_in_reset          = (tick_state == TICK_RESET);
    assign enumeration_in_reset   = (enumeration_state == ENUMERATION_RESET);

    // control queue
    assign ctrl_queue_has_space   = (ctrl_queue_count < $bits(ctrl_queue_count)'(CTRL_QUEUE_DEPTH));
    assign ctrl_queue_corrupt     = (ctrl_queue_count > $bits(ctrl_queue_count)'(CTRL_QUEUE_DEPTH));   // impossible unless upset -> heal
    assign ctrl_queue_head_header = ctrl_queue_header[ctrl_queue_read_ptr];
    assign ctrl_reply_valid       = (ctrl_queue_count != 0) && !ctrl_queue_corrupt;
    assign ctrl_reply_data        = (ctrl_queue_beat == 2'd0) ? ctrl_queue_header[ctrl_queue_read_ptr]
                                  : (ctrl_queue_beat == 2'd1) ? ctrl_queue_payload[ctrl_queue_read_ptr]
                                                              : ctrl_queue_payload2[ctrl_queue_read_ptr];
    // entries are built here with len 0..2; beat 2 always ends a frame
    assign ctrl_reply_last        = ({6'd0, ctrl_queue_beat} == ctrl_queue_head_header.len) || (ctrl_queue_beat == 2'd2);
    assign ctrl_reply_beat_sent   = (tx_state == TX_CTRL_REPLY) && tx_beat_sent;

    // push arbitration: RX execute > DONE > TOPO_CHANGE > barrier TICK
    assign done_push              = (tick_state == TICK_SEND_DONE);
    assign topology_push          = topology_change_pending;
    assign barrier_tick_push      = IS_MASTER && i_barrier_tick_valid;
    assign execute_push_accepted  = execute_push && ctrl_queue_has_space;
    assign done_push_accepted     = done_push && ctrl_queue_has_space && !execute_push;
    assign topology_push_accepted = topology_push && ctrl_queue_has_space && !execute_push && !done_push;

    // TX merge
    assign host_in_valid_master   = IS_MASTER && i_host_in_tvalid;
    assign tx_beat_sent           = o_tx_tvalid & i_tx_tready;

    // lost-frame check
    assign core_out_header        = i_core_out_tdata;
    assign core_header_sent       = (tx_state == TX_CORE_FRAME) && tx_first_beat && tx_beat_sent;
    assign rx_counted_spike_done  = (rx_state == RX_TO_CORE) && rx_beat_taken && i_rx_tlast && !i_rx_tuser &&
                                    rx_frame_counted && i_cfg_job_id != 0;

    // RX
    assign rx_header                 = i_rx_tdata;
    assign ctrl_opcode               = ctrl_header.arg[31:24];
    assign other_link_port           = (ctrl_source_port == PORT_A) ? PORT_B : PORT_A;
    assign message_side              = ctrl_header.arg[8];
    assign message_position          = ctrl_header.arg[7:0];
    assign set_num_side_a_count      = ctrl_header.arg[7:0];
    assign set_num_side_b_count      = ctrl_header.arg[15:8];
    assign set_num_node_id           = IS_MASTER ? 8'd0
                                     : node_id_at(enumeration_side, enumeration_position, set_num_side_a_count, set_num_side_b_count);
    assign enumeration_request       = IS_MASTER && (enumeration_state == ENUMERATION_KICK);
    assign enumeration_request_taken = enumeration_request && (rx_state == RX_EXPECT_HEADER);
    assign execute_waiting           = (ctrl_opcode == OP_LOAD_END) && !i_weight_memory_idle && !load_ack_forced;
    assign execute_done              = (rx_state == RX_CTRL_EXECUTE) && !execute_waiting &&
                                       (!execute_push || execute_push_accepted);
    assign rx_beat_taken             = i_rx_tvalid & o_rx_tready;
    assign core_terminator_sent      = (rx_state == RX_CORE_TERMINATOR) && i_core_in_tready;
    assign host_terminator_sent      = (rx_state == RX_HOST_TERMINATOR) && i_host_out_tready;

    // events decided by RX execute and consumed by the other FSMs
    assign tick_start           = execute_done && ctrl_opcode == OP_TICK && i_cfg_job_id != 0 &&
                                  ctrl_payload_word0[63:32] == i_cfg_job_id;
    assign topology_change_seen = IS_MASTER && execute_done && ctrl_opcode == OP_TOPO_CHANGE;

    //! Queue push mux: picks the highest-priority request and builds its entry
    always_comb begin : queue_push_select
        queue_push         = 1'b0;
        queue_push_header  = '0;
        queue_push_payload  = '0;
        queue_push_payload2 = '0;
        if (execute_push_accepted) begin
            queue_push         = 1'b1;
            queue_push_header  = execute_push_header;
            queue_push_payload = execute_push_payload;
        end else if (done_push_accepted) begin
            queue_push         = 1'b1;
            queue_push_header   = mk_ctrl(OP_DONE, 1'b0, 8'd0, node_id_reg, 8'd2, {23'd0, tick_error});
            queue_push_payload  = {current_job_id, current_timestep};
            queue_push_payload2 = {sent_output_frames, sent_broadcast_frames, sent_unicast_frames, reported_spike_frames};
        end else if (topology_push_accepted) begin
            queue_push         = 1'b1;
            queue_push_header  = mk_ctrl(OP_TOPO_CHANGE, 1'b0, 8'd0, node_id_reg, 8'd0, 24'd0);
        end else if (barrier_tick_push && o_barrier_tick_ready) begin
            queue_push         = 1'b1;
            queue_push_header  = mk_ctrl(OP_TICK, 1'b0, NODE_BROADCAST, node_id_reg, 8'd1, 24'd0);
            queue_push_payload = {i_barrier_tick_job_id, i_barrier_tick_timestep};
        end
    end

    //! RX execute: the reply (if any) a control message pushes into the queue
    always_comb begin : execute_reply_build
        execute_push         = 1'b0;
        execute_push_header  = '0;
        execute_push_payload = '0;
        if (rx_state == RX_CTRL_EXECUTE) begin
            case (ctrl_opcode)
                // master: enumerate side A first, side B next; no link -> alone
                OP_ENUM_START: if (IS_MASTER) begin
                    if (i_link_up[0])
                        execute_push_header = mk_ctrl(OP_ENUM, 1'b1, 8'(PORT_A), 8'd0, 8'd0, {15'd0, SIDE_A, 8'd1});
                    else if (i_link_up[1])
                        execute_push_header = mk_ctrl(OP_ENUM, 1'b1, 8'(PORT_B), 8'd0, 8'd0, {15'd0, SIDE_B, 8'd1});
                    else
                        execute_push_header = mk_ctrl(OP_SET_NUM, 1'b0, NODE_BROADCAST, 8'd0, 8'd0, 24'd0);
                    execute_push = 1'b1;
                end
                // daughter: pass the next position on, or report the side's length
                OP_ENUM: if (!IS_MASTER && ctrl_source_port != PORT_LOCAL) begin
                    if (i_link_up[other_link_port == PORT_B])
                        execute_push_header = mk_ctrl(OP_ENUM, 1'b1, 8'(other_link_port), NODE_PENDING, 8'd0,
                                                      {15'd0, message_side, message_position + 8'd1});
                    else
                        execute_push_header = mk_ctrl(OP_ENUM_DONE, 1'b0, 8'd0, NODE_PENDING, 8'd0,
                                                      {15'd0, message_side, message_position});
                    execute_push = 1'b1;
                end
                // master: side A counted -> enumerate side B (if up); side B counted -> SET_NUM
                OP_ENUM_DONE: if (IS_MASTER) begin
                    if (message_side == SIDE_A && i_link_up[1])
                        execute_push_header = mk_ctrl(OP_ENUM, 1'b1, 8'(PORT_B), 8'd0, 8'd0, {15'd0, SIDE_B, 8'd1});
                    else if (message_side == SIDE_A)
                        execute_push_header = mk_ctrl(OP_SET_NUM, 1'b0, NODE_BROADCAST, 8'd0, 8'd0, {8'd0, 8'd0, message_position});
                    else
                        execute_push_header = mk_ctrl(OP_SET_NUM, 1'b0, NODE_BROADCAST, 8'd0, 8'd0,
                                                      {8'd0, message_position, found_side_a_count});
                    execute_push = 1'b1;
                end
                OP_LOAD_END: if (i_weight_memory_idle || load_ack_forced) begin
                    execute_push_header  = mk_ctrl(OP_LOAD_ACK, 1'b0, 8'd0, node_id_reg, 8'd1,
                                                   {23'd0, load_error | load_ack_forced});
                    execute_push_payload = {ctrl_payload_word0[63:32], 32'd0};
                    execute_push         = 1'b1;
                end
                default: ;
            endcase
        end
    end

    // ---------------- Watchdogs ----------------
    snn_progress_watchdog #(.COUNT_WIDTH(32)) u_rx_watchdog (
        .i_clk(i_clk), .i_rst(i_rst), .i_limit_cycles(32'(WATCHDOG_CYCLES)),
        .i_arm(rx_state != RX_EXPECT_HEADER && rx_state != RX_RESET),
        .i_progress(rx_beat_taken || execute_done || core_terminator_sent || host_terminator_sent),
        .o_expired_pulse(rx_watchdog_expired));

    snn_progress_watchdog #(.COUNT_WIDTH(32)) u_tx_watchdog (
        .i_clk(i_clk), .i_rst(i_rst), .i_limit_cycles(32'(WATCHDOG_CYCLES)),
        .i_arm((tx_state == TX_CORE_FRAME && !i_core_out_tvalid) || (tx_state == TX_HOST_FRAME && !host_in_valid_master)),
        .i_progress(tx_beat_sent), .o_expired_pulse(tx_watchdog_expired));

    snn_progress_watchdog #(.COUNT_WIDTH(32)) u_tick_watchdog (
        .i_clk(i_clk), .i_rst(i_rst), .i_limit_cycles(32'(TICK_WATCHDOG_CYCLES)),
        .i_arm(tick_state == TICK_RUNNING), .i_progress(i_core_tick_done), .o_expired_pulse(tick_watchdog_expired));

    snn_progress_watchdog #(.COUNT_WIDTH(32)) u_enumeration_watchdog (
        .i_clk(i_clk), .i_rst(i_rst), .i_limit_cycles(IS_MASTER ? 32'(ENUMERATION_WATCHDOG_CYCLES) : 32'd0),
        .i_arm(enumeration_state == ENUMERATION_WAIT), .i_progress(1'b0), .o_expired_pulse(enumeration_watchdog_expired));

    // ---------------- FSM: RX ----------------
    //! RX next-state logic: stay by default, then the transitions
    always_comb begin : rx_next_state_logic
        rx_next_state = rx_state;
        if (i_rst) rx_next_state = RX_RESET;
        else case (rx_state)
            RX_RESET: rx_next_state = RX_EXPECT_HEADER;                               // leave reset once rst is low
            RX_EXPECT_HEADER: begin
                if (enumeration_request) rx_next_state = RX_CTRL_EXECUTE;            // master: run ENUM_START
                else if (i_rx_tvalid) begin
                    // (enum ternaries written as if/else for Icarus)
                    if (i_rx_tuser) begin
                        rx_next_state = RX_EXPECT_HEADER;                             // stray terminator
                    end else if (rx_header.ptype == PKT_SPIKE) begin
                        if (core_owed_terminator) rx_next_state = RX_CORE_TERMINATOR;
                        else                      rx_next_state = RX_TO_CORE;
                    end else if (rx_header.ptype == PKT_OUT && IS_MASTER) begin
                        if (host_owed_terminator) rx_next_state = RX_HOST_TERMINATOR;
                        else                      rx_next_state = RX_TO_HOST;
                    end else if (rx_header.ptype == PKT_WR) begin
                        if (i_rx_tlast) rx_next_state = RX_EXPECT_HEADER;
                        else          rx_next_state = RX_WEIGHT_ADDR;
                    end else if (rx_header.ptype == PKT_CTRL) begin
                        if (i_rx_tlast) rx_next_state = RX_CTRL_EXECUTE;
                        else          rx_next_state = RX_CTRL_PAYLOAD;
                    end else begin                                                    // unknown type: drop
                        if (i_rx_tlast) rx_next_state = RX_EXPECT_HEADER;
                        else          rx_next_state = RX_DROP_FRAME;
                    end
                end
            end
            RX_CORE_TERMINATOR: begin
                if (core_terminator_sent)     rx_next_state = RX_TO_CORE;
                else if (rx_watchdog_expired) rx_next_state = RX_DROP_FRAME;          // core still dead: drop this frame
            end
            RX_HOST_TERMINATOR: begin
                if (host_terminator_sent)     rx_next_state = RX_TO_HOST;
                else if (rx_watchdog_expired) rx_next_state = RX_DROP_FRAME;
            end
            RX_TO_CORE, RX_TO_HOST: begin
                if (rx_beat_taken && i_rx_tlast) rx_next_state = RX_EXPECT_HEADER;
                else if (rx_watchdog_expired)  rx_next_state = RX_DROP_FRAME;         // consumer stuck
            end
            RX_DROP_FRAME: begin
                if (rx_beat_taken && i_rx_tlast) rx_next_state = RX_EXPECT_HEADER;
                else if (rx_watchdog_expired)  rx_next_state = RX_EXPECT_HEADER;
            end
            RX_WEIGHT_ADDR: begin
                if (rx_beat_taken) begin
                    if (i_rx_tuser || i_rx_tlast) rx_next_state = RX_EXPECT_HEADER;
                    else                      rx_next_state = RX_WEIGHT_DATA;
                end else if (rx_watchdog_expired) rx_next_state = RX_EXPECT_HEADER;
            end
            RX_WEIGHT_DATA: begin
                if (rx_beat_taken) begin
                    if (i_rx_tuser || i_rx_tlast) rx_next_state = RX_EXPECT_HEADER;
                end else if (rx_watchdog_expired) rx_next_state = RX_DROP_FRAME;     // memory stuck
            end
            RX_CTRL_PAYLOAD: begin
                if (rx_beat_taken) begin
                    if (i_rx_tuser)      rx_next_state = RX_EXPECT_HEADER;              // aborted control message
                    else if (i_rx_tlast) rx_next_state = RX_CTRL_EXECUTE;
                end else if (rx_watchdog_expired) rx_next_state = RX_EXPECT_HEADER;
            end
            RX_CTRL_EXECUTE: begin
                if (execute_done) rx_next_state = RX_EXPECT_HEADER;
                else if (rx_watchdog_expired) begin
                    // LOAD_END: first expiry forces an error LOAD_ACK; otherwise abandon
                    if (!(ctrl_opcode == OP_LOAD_END && !load_ack_forced)) rx_next_state = RX_EXPECT_HEADER;
                end
            end
            default: rx_next_state = RX_RESET;                                        // self-healing: illegal encoding -> reset
        endcase
    end

    //! RX state register (no reset branch: reset is the RX_RESET state)
    always_ff @(posedge i_clk) begin : rx_state_register
        rx_state <= rx_next_state;
    end

    // ---------------- FSM: TX merge ----------------
    //! TX next-state logic: control replies first, then core, then host
    always_comb begin : tx_next_state_logic
        tx_next_state = tx_state;
        if (i_rst) tx_next_state = TX_RESET;
        else case (tx_state)
            TX_RESET: tx_next_state = TX_IDLE;                                        // leave reset once rst is low
            TX_IDLE: begin
                if (ctrl_reply_valid)                                 tx_next_state = TX_CTRL_REPLY;
                else if (i_core_out_tvalid && !discard_core_frame)      tx_next_state = TX_CORE_FRAME;
                else if (host_in_valid_master && !discard_host_frame) tx_next_state = TX_HOST_FRAME;
            end
            TX_CTRL_REPLY: if (tx_beat_sent && o_tx_tlast) tx_next_state = TX_IDLE;
            TX_CORE_FRAME, TX_HOST_FRAME: begin
                if (tx_watchdog_expired)          tx_next_state = TX_TERMINATOR;      // source stalled mid-frame
                else if (tx_beat_sent && o_tx_tlast) tx_next_state = TX_IDLE;
            end
            TX_TERMINATOR: if (tx_beat_sent) tx_next_state = TX_IDLE;
            default:                         tx_next_state = TX_RESET;                // self-healing: illegal encoding -> reset
        endcase
    end

    //! TX state register (no reset branch: reset is the TX_RESET state)
    always_ff @(posedge i_clk) begin : tx_state_register
        tx_state <= tx_next_state;
    end

    // ---------------- FSM: timestep ----------------
    //! Tick next-state logic: reset first; otherwise a TICK for our job always (re)starts a timestep
    always_comb begin : tick_next_state_logic
        tick_next_state = tick_state;
        if (i_rst) tick_next_state = TICK_RESET;
        else begin
            case (tick_state)
                TICK_RESET: tick_next_state = TICK_IDLE;                              // leave reset once rst is low
                TICK_IDLE: ;
                TICK_RUNNING: if (i_core_tick_done || tick_watchdog_expired) tick_next_state = TICK_SEND_DONE;
                TICK_SEND_DONE: if (done_push_accepted) tick_next_state = TICK_IDLE;
                default: tick_next_state = TICK_RESET;                                // self-healing: illegal encoding -> reset
            endcase
            if (tick_start) tick_next_state = TICK_RUNNING;
        end
    end

    //! Tick state register (no reset branch: reset is the TICK_RESET state)
    always_ff @(posedge i_clk) begin : tick_state_register
        tick_state <= tick_next_state;
    end

    // ---------------- FSM: enumeration (master) ----------------
    //! Enumeration next-state logic: reset first; daughters stay in ENUMERATION_NO_LINK
    always_comb begin : enumeration_next_state_logic
        enumeration_next_state = enumeration_state;
        if (i_rst) begin
            enumeration_next_state = ENUMERATION_RESET;
        end else if (IS_MASTER) begin
            case (enumeration_state)
                ENUMERATION_RESET: enumeration_next_state = ENUMERATION_NO_LINK;    // leave reset once rst is low
                ENUMERATION_NO_LINK: if (i_link_up != 2'b00) enumeration_next_state = ENUMERATION_DELAY;
                ENUMERATION_DELAY: begin
                    if (i_link_up == 2'b00)                                          enumeration_next_state = ENUMERATION_NO_LINK;
                    else if (auto_enumeration_count >= AUTO_ENUMERATION_DELAY_CYCLES) enumeration_next_state = ENUMERATION_KICK;
                end
                ENUMERATION_KICK: if (enumeration_request_taken) enumeration_next_state = ENUMERATION_WAIT;
                ENUMERATION_WAIT: begin
                    if (enumeration_done_reg)              enumeration_next_state = ENUMERATION_COMPLETE;
                    else if (enumeration_watchdog_expired) enumeration_next_state = ENUMERATION_KICK;   // retry
                end
                ENUMERATION_COMPLETE: if (i_link_up != link_up_previous || topology_change_seen) begin
                    if (i_link_up != 2'b00) enumeration_next_state = ENUMERATION_DELAY;
                    else                  enumeration_next_state = ENUMERATION_NO_LINK;
                end
                default: enumeration_next_state = ENUMERATION_RESET;                 // self-healing: illegal encoding -> reset
            endcase
            if (i_enumeration_start) enumeration_next_state = ENUMERATION_KICK;
        end else begin
            enumeration_next_state = ENUMERATION_NO_LINK;                         // daughter (also how it leaves reset)
        end
    end

    //! Enumeration state register (no reset branch: reset is the ENUMERATION_RESET state)
    always_ff @(posedge i_clk) begin : enumeration_state_register
        enumeration_state <= enumeration_next_state;
    end

    // ---------------- State outputs: control reply queue ----------------
    //! Control reply queue: push, pop beat by beat, self-heal on an impossible count; reset values in TX_RESET
    always_ff @(posedge i_clk) begin : ctrl_queue
        if (tx_in_reset) begin
            ctrl_queue_count        <= '0;
            ctrl_queue_write_ptr    <= '0;
            ctrl_queue_read_ptr     <= '0;
            ctrl_queue_beat         <= '0;
        end else if (ctrl_queue_corrupt) begin                                     // self-heal
            ctrl_queue_count        <= '0;
            ctrl_queue_write_ptr    <= '0;
            ctrl_queue_read_ptr     <= '0;
            ctrl_queue_beat         <= '0;
        end else begin
            if (queue_push) begin
                ctrl_queue_header[ctrl_queue_write_ptr]   <= queue_push_header;
                ctrl_queue_payload[ctrl_queue_write_ptr]  <= queue_push_payload;
                ctrl_queue_payload2[ctrl_queue_write_ptr] <= queue_push_payload2;
                ctrl_queue_write_ptr                      <= ctrl_queue_write_ptr + 1'b1;
            end
            if (ctrl_reply_beat_sent) begin
                if (ctrl_reply_last) begin
                    ctrl_queue_beat     <= '0;
                    ctrl_queue_read_ptr <= ctrl_queue_read_ptr + 1'b1;
                end else begin
                    ctrl_queue_beat     <= ctrl_queue_beat + 2'd1;
                end
            end
            ctrl_queue_count <= ctrl_queue_count + (queue_push ? 3'd1 : 3'd0)
                                                 - ((ctrl_reply_beat_sent && ctrl_reply_last) ? 3'd1 : 3'd0);
        end
    end

    // ---------------- State outputs: topology change (daughter) ----------------
    //! Daughter: a link change on an enumerated node queues one TOPO_CHANGE to the master; reset values in ENUMERATION_RESET
    always_ff @(posedge i_clk) begin : topology_change_request
        if (enumeration_in_reset) begin
            topology_change_pending <= 1'b0;
        end else begin
            if (topology_push_accepted) topology_change_pending <= 1'b0;
            if (!IS_MASTER && node_id_valid_reg && i_link_up != link_up_previous &&
                upstream_port_reg != PORT_NONE && i_link_up[upstream_port_reg == PORT_B])
                topology_change_pending <= 1'b1;
        end
    end

    // ---------------- State outputs: TX discard flags ----------------
    //! Marks a core / host frame cut by the TX watchdog; cleared when its tlast arrives; reset values in TX_RESET
    always_ff @(posedge i_clk) begin : tx_discard_flags
        if (tx_in_reset) begin
            discard_core_frame <= 1'b0;
            discard_host_frame <= 1'b0;
        end else begin
            if (discard_core_frame && tx_state != TX_CORE_FRAME && i_core_out_tvalid && i_core_out_tlast)
                discard_core_frame <= 1'b0;
            if (discard_host_frame && tx_state != TX_HOST_FRAME && host_in_valid_master && i_host_in_tlast)
                discard_host_frame <= 1'b0;
            if (tx_state == TX_CORE_FRAME && tx_watchdog_expired) discard_core_frame <= 1'b1;
            if (tx_state == TX_HOST_FRAME && tx_watchdog_expired) discard_host_frame <= 1'b1;
        end
    end

    // ---------------- State outputs: lost-frame check, send side ----------------
    //! Header tracking of core / host frames, and the counted frames the core started in
    //! this timestep (cleared when DONE is queued and at every TICK); reset values in TX_RESET
    always_ff @(posedge i_clk) begin : sent_frame_counters
        if (tx_in_reset) begin
            tx_first_beat         <= 1'b1;
            sent_unicast_frames   <= '0;
            sent_broadcast_frames <= '0;
            sent_output_frames    <= '0;
        end else begin
            if (tx_state == TX_CORE_FRAME || tx_state == TX_HOST_FRAME) begin
                if (tx_beat_sent) tx_first_beat <= o_tx_tlast;        // after a frame's last beat: header again
            end else begin
                tx_first_beat <= 1'b1;
            end
            if (done_push_accepted || tick_start) begin
                sent_unicast_frames   <= '0;
                sent_broadcast_frames <= '0;
                sent_output_frames    <= '0;
            end else if (core_header_sent) begin
                if (core_out_header.ptype == PKT_SPIKE && core_out_header.dst == NODE_BROADCAST)
                    sent_broadcast_frames <= sent_broadcast_frames + 16'd1;
                else if (core_out_header.ptype == PKT_SPIKE)
                    sent_unicast_frames   <= sent_unicast_frames + 16'd1;
                else if (core_out_header.ptype == PKT_OUT)
                    sent_output_frames    <= sent_output_frames + 16'd1;
            end
        end
    end

    // ---------------- State outputs: lost-frame check, receive side ----------------
    //! Counted spike frames delivered complete to the core since the last TICK (only
    //! while this node owns a job), captured for DONE at every TICK; reset values in RX_RESET
    always_ff @(posedge i_clk) begin : received_frame_counters
        if (rx_in_reset) begin
            rx_frame_counted      <= 1'b0;
            received_spike_frames <= '0;
            reported_spike_frames <= '0;
        end else begin
            if (rx_state == RX_EXPECT_HEADER && i_rx_tvalid)
                rx_frame_counted <= rx_header.flags[FLAG_COUNTED] && !rx_header.flags[FLAG_PERSISTENT];
            if (tick_start) begin
                reported_spike_frames <= received_spike_frames;
                received_spike_frames <= '0;
            end else if (rx_counted_spike_done) begin
                received_spike_frames <= received_spike_frames + 16'd1;
            end
        end
    end

    // ---------------- State outputs: RX control message capture ----------------
    //! Captures the control header, its source port and up to two payload beats; reset values in RX_RESET
    always_ff @(posedge i_clk) begin : ctrl_message_capture
        if (rx_in_reset) begin
            ctrl_header        <= '0;
            ctrl_source_port   <= '0;
            ctrl_payload_word0 <= '0;
            ctrl_payload_word1 <= '0;
            ctrl_payload_index <= '0;
            load_ack_forced    <= 1'b0;
        end else begin
            case (rx_state)
                RX_EXPECT_HEADER: begin
                    if (enumeration_request) begin
                        ctrl_header      <= mk_ctrl(OP_ENUM_START, 1'b0, 8'd0, 8'd0, 8'd0, 24'd0);
                        ctrl_source_port <= PORT_LOCAL;
                    end else if (i_rx_tvalid && !i_rx_tuser && rx_header.ptype == PKT_CTRL) begin
                        ctrl_header        <= rx_header;
                        ctrl_source_port   <= i_rx_source_port;
                        ctrl_payload_index <= '0;
                        ctrl_payload_word0 <= '0;
                        ctrl_payload_word1 <= '0;
                        load_ack_forced    <= 1'b0;
                    end
                end
                RX_CTRL_PAYLOAD: if (rx_beat_taken && !i_rx_tuser) begin
                    if (ctrl_payload_index == 8'd0) ctrl_payload_word0 <= i_rx_tdata;
                    if (ctrl_payload_index == 8'd1) ctrl_payload_word1 <= i_rx_tdata;
                    ctrl_payload_index <= ctrl_payload_index + 1'b1;
                end
                RX_CTRL_EXECUTE: if (!execute_done && rx_watchdog_expired &&
                                     ctrl_opcode == OP_LOAD_END && !load_ack_forced)
                    load_ack_forced <= 1'b1;                                         // acknowledge with error
                default: ;
            endcase
        end
    end

    // ---------------- State outputs: owed terminators ----------------
    //! A consumer cut off mid-frame is owed a terminator before its next frame; reset values in RX_RESET
    always_ff @(posedge i_clk) begin : owed_terminators
        if (rx_in_reset) begin
            core_owed_terminator <= 1'b0;
            host_owed_terminator <= 1'b0;
        end else begin
            case (rx_state)
                RX_CORE_TERMINATOR: if (core_terminator_sent) core_owed_terminator <= 1'b0;
                RX_HOST_TERMINATOR: if (host_terminator_sent) host_owed_terminator <= 1'b0;
                RX_TO_CORE: if (!(rx_beat_taken && i_rx_tlast) && rx_watchdog_expired) core_owed_terminator <= 1'b1;
                RX_TO_HOST: if (!(rx_beat_taken && i_rx_tlast) && rx_watchdog_expired) host_owed_terminator <= 1'b1;
                default: ;
            endcase
        end
    end

    // ---------------- State outputs: load error ----------------
    //! Set by an aborted or stuck weight frame, cleared by JOB_ASSIGN (a new load); reset values in RX_RESET
    always_ff @(posedge i_clk) begin : load_error_flag
        if (rx_in_reset) begin
            load_error <= 1'b0;
        end else begin
            case (rx_state)
                RX_WEIGHT_ADDR, RX_WEIGHT_DATA: begin
                    if (rx_beat_taken ? i_rx_tuser : rx_watchdog_expired) load_error <= 1'b1;
                end
                RX_CTRL_EXECUTE: if (execute_done && ctrl_opcode == OP_JOB_ASSIGN) load_error <= 1'b0;
                default: ;
            endcase
        end
    end

    // ---------------- State outputs: timestep ----------------
    //! Timestep bookkeeping: job / timestep of the current TICK, its error flag; reset values in TICK_RESET
    always_ff @(posedge i_clk) begin : timestep_tracking
        if (tick_in_reset) begin
            tick_error       <= 1'b0;
            current_job_id   <= '0;
            current_timestep <= '0;
        end else begin
            if (tick_state == TICK_RUNNING) begin
                if (i_core_tick_done)             tick_error <= 1'b0;
                else if (tick_watchdog_expired) tick_error <= 1'b1;
            end
            if (tick_start) begin
                tick_error       <= 1'b0;
                current_job_id   <= ctrl_payload_word0[63:32];
                current_timestep <= ctrl_payload_word0[31:0];
            end
        end
    end

    // ---------------- State outputs: enumeration timing ----------------
    //! Master: counts link-up cycles before auto-enumeration; remembers link_up for change detection; reset values in ENUMERATION_RESET
    always_ff @(posedge i_clk) begin : enumeration_timing
        if (enumeration_in_reset) begin
            auto_enumeration_count <= '0;
            link_up_previous       <= '0;
        end else begin
            link_up_previous <= i_link_up;
            if (IS_MASTER) begin
                case (enumeration_state)
                    ENUMERATION_NO_LINK: auto_enumeration_count <= '0;
                    ENUMERATION_DELAY: if (i_link_up != 2'b00 && auto_enumeration_count < AUTO_ENUMERATION_DELAY_CYCLES)
                        auto_enumeration_count <= auto_enumeration_count + 1;
                    ENUMERATION_COMPLETE: if (i_link_up != link_up_previous || topology_change_seen)
                        auto_enumeration_count <= '0;
                    default: ;
                endcase
            end
        end
    end

    // ---------------- Outputs ----------------
    //! Output registers: identity, chain layout and enumeration bookkeeping (RX execute of ENUM / ENUM_START / ENUM_DONE / SET_NUM); reset values in ENUMERATION_RESET
    always_ff @(posedge i_clk) begin : identity_output_registers
        if (enumeration_in_reset) begin
            node_id_reg                     <= IS_MASTER ? 8'd0 : 8'hFF;
            node_id_valid_reg               <= IS_MASTER;
            num_nodes_reg                   <= IS_MASTER ? 8'd1 : 8'd0;
            side_a_count_reg                <= '0;
            side_b_count_reg                <= '0;
            enumeration_side                <= SIDE_A;
            enumeration_position            <= '0;
            found_side_a_count              <= '0;
            upstream_port_reg               <= PORT_NONE;
            downstream_port_reg             <= PORT_NONE;
            enumeration_done_reg            <= 1'b0;
            enumeration_write_pulse_reg     <= 1'b0;
            enumeration_write_node_id_reg   <= '0;
            enumeration_write_num_nodes_reg <= '0;
        end else begin
            enumeration_write_pulse_reg <= 1'b0;
            if (execute_done) begin
                case (ctrl_opcode)
                    // daughter: remember side / position; provisional ID until SET_NUM
                    OP_ENUM: if (!IS_MASTER && ctrl_source_port != PORT_LOCAL) begin
                        node_id_reg                     <= NODE_PENDING;
                        node_id_valid_reg               <= 1'b1;
                        enumeration_side                <= message_side;
                        enumeration_position            <= message_position;
                        upstream_port_reg               <= ctrl_source_port;
                        downstream_port_reg             <= i_link_up[other_link_port == PORT_B] ? other_link_port : PORT_NONE;
                        enumeration_done_reg            <= 1'b0;
                    end
                    // master: new enumeration (the master routes by side, it has no up/downstream port)
                    OP_ENUM_START: if (IS_MASTER) begin
                        found_side_a_count   <= '0;
                        enumeration_done_reg <= 1'b0;
                    end
                    OP_ENUM_DONE: if (IS_MASTER && message_side == SIDE_A) found_side_a_count <= message_position;
                    // everyone: final layout and ID (a daughter never reached by ENUM keeps its ID)
                    OP_SET_NUM: begin
                        num_nodes_reg                   <= 8'd1 + set_num_side_a_count + set_num_side_b_count;
                        side_a_count_reg                <= set_num_side_a_count;
                        side_b_count_reg                <= set_num_side_b_count;
                        if (IS_MASTER || enumeration_position != 8'd0) node_id_reg <= set_num_node_id;
                        enumeration_done_reg            <= 1'b1;
                        enumeration_write_pulse_reg     <= 1'b1;
                        enumeration_write_node_id_reg   <= (IS_MASTER || enumeration_position != 8'd0) ? set_num_node_id : node_id_reg;
                        enumeration_write_num_nodes_reg <= 8'd1 + set_num_side_a_count + set_num_side_b_count;
                    end
                    default: ;
                endcase
            end
        end
    end

    //! Output registers: job ownership writes (JOB_ASSIGN / JOB_RELEASE); reset values in RX_RESET
    always_ff @(posedge i_clk) begin : job_output_registers
        if (rx_in_reset) begin
            job_write_pulse_reg    <= 1'b0;
            job_write_id_reg       <= '0;
            job_write_neurons_reg  <= '0;
            job_write_synapses_reg <= '0;
        end else begin
            job_write_pulse_reg <= 1'b0;
            if (execute_done && ctrl_opcode == OP_JOB_ASSIGN) begin
                job_write_pulse_reg    <= 1'b1;
                job_write_id_reg       <= ctrl_payload_word0[63:32];
                job_write_neurons_reg  <= ctrl_payload_word0[31:0];
                job_write_synapses_reg <= ctrl_payload_word1[63:32];
            end else if (execute_done && ctrl_opcode == OP_JOB_RELEASE &&
                         i_cfg_job_id == ctrl_payload_word0[63:32] && i_cfg_job_id != 0) begin
                job_write_pulse_reg    <= 1'b1;
                job_write_id_reg       <= '0;
                job_write_neurons_reg  <= '0;
                job_write_synapses_reg <= '0;
            end
        end
    end

    //! Output registers: core tick pulse / timestep, mid_timestep, TICK overrun counter; reset values in TICK_RESET
    always_ff @(posedge i_clk) begin : tick_output_registers
        if (tick_in_reset) begin
            core_tick_pulse_reg    <= 1'b0;
            core_tick_timestep_reg <= '0;
            mid_timestep_reg       <= 1'b0;
            tick_overrun_count_reg <= '0;
        end else begin
            core_tick_pulse_reg <= tick_start;
            // TICK_RESET (next state while rst is high) and TICK_IDLE both decode as "no timestep"
            mid_timestep_reg    <= (tick_next_state == TICK_RUNNING || tick_next_state == TICK_SEND_DONE);
            if (tick_start) begin
                core_tick_timestep_reg <= ctrl_payload_word0[31:0];
                if ((tick_state == TICK_RUNNING || tick_state == TICK_SEND_DONE) && ~&tick_overrun_count_reg)
                    tick_overrun_count_reg <= tick_overrun_count_reg + 1'b1;
            end
        end
    end

    //! Output register: weight write address (address beat, then +8 per data beat); reset values in RX_RESET
    always_ff @(posedge i_clk) begin : weight_address_output_register
        if (rx_in_reset) begin
            weight_write_addr_reg <= '0;
        end else if (rx_beat_taken) begin
            if (rx_state == RX_WEIGHT_ADDR)                    weight_write_addr_reg <= i_rx_tdata;
            else if (rx_state == RX_WEIGHT_DATA && !i_rx_tuser)  weight_write_addr_reg <= weight_write_addr_reg + 64'd8;
        end
    end

    //! Output registers: LOAD_ACK / DONE events to the barrier controller (master); reset values in RX_RESET
    always_ff @(posedge i_clk) begin : barrier_event_output_registers
        if (rx_in_reset) begin
            barrier_event_valid_reg       <= 1'b0;
            barrier_event_opcode_reg      <= '0;
            barrier_event_source_node_reg <= '0;
            barrier_event_error_reg       <= 1'b0;
            barrier_event_job_id_reg      <= '0;
            barrier_event_value_reg       <= '0;
            barrier_event_frame_counts_reg <= '0;
            host_out_frame_pulse_reg      <= 1'b0;
        end else begin
            // master: a counted PKT_OUT frame reached the host complete
            host_out_frame_pulse_reg <= IS_MASTER && rx_state == RX_TO_HOST && rx_beat_taken && i_rx_tlast &&
                                        !i_rx_tuser && rx_frame_counted;
            barrier_event_valid_reg <= 1'b0;
            if (IS_MASTER && execute_done && (ctrl_opcode == OP_LOAD_ACK || ctrl_opcode == OP_DONE)) begin
                barrier_event_valid_reg       <= 1'b1;
                barrier_event_opcode_reg      <= ctrl_opcode;
                barrier_event_source_node_reg <= ctrl_header.src;
                barrier_event_error_reg       <= ctrl_header.arg[CTRL_ERR_BIT];
                barrier_event_job_id_reg      <= ctrl_payload_word0[63:32];
                barrier_event_value_reg       <= ctrl_payload_word0[31:0];
                barrier_event_frame_counts_reg <= ctrl_payload_word1;   // 0 for LOAD_ACK and for a 1-beat DONE
            end
        end
    end

    //! Output register: dropped-frame counter (stray terminator, unknown type, aborted control message); reset values in RX_RESET
    always_ff @(posedge i_clk) begin : rx_drop_counter
        if (rx_in_reset) begin
            rx_drop_count_reg <= '0;
        end else if (~&rx_drop_count_reg) begin
            if (rx_state == RX_EXPECT_HEADER && !enumeration_request && i_rx_tvalid &&
                (i_rx_tuser || !(rx_header.ptype == PKT_SPIKE || (rx_header.ptype == PKT_OUT && IS_MASTER) ||
                               rx_header.ptype == PKT_WR || rx_header.ptype == PKT_CTRL)))
                rx_drop_count_reg <= rx_drop_count_reg + 1'b1;
            else if (rx_state == RX_CTRL_PAYLOAD && rx_beat_taken && i_rx_tuser)
                rx_drop_count_reg <= rx_drop_count_reg + 1'b1;
        end
    end

    // ---------------- Final assigns ----------------
    assign o_node_id                     = node_id_reg;
    assign o_node_id_valid               = node_id_valid_reg;
    assign o_num_nodes                   = num_nodes_reg;
    assign o_side_a_count                = side_a_count_reg;
    assign o_side_b_count                = side_b_count_reg;
    assign o_upstream_port               = upstream_port_reg;
    assign o_downstream_port             = downstream_port_reg;
    assign o_enumeration_done            = enumeration_done_reg;
    assign o_enumeration_write_pulse     = enumeration_write_pulse_reg;
    assign o_enumeration_write_node_id   = enumeration_write_node_id_reg;
    assign o_enumeration_write_num_nodes = enumeration_write_num_nodes_reg;
    assign o_job_write_pulse             = job_write_pulse_reg;
    assign o_job_write_id                = job_write_id_reg;
    assign o_job_write_neurons           = job_write_neurons_reg;
    assign o_job_write_synapses          = job_write_synapses_reg;
    assign o_core_tick_pulse             = core_tick_pulse_reg;
    assign o_core_tick_timestep          = core_tick_timestep_reg;
    assign o_mid_timestep                = mid_timestep_reg;
    assign o_weight_write_addr           = weight_write_addr_reg;
    assign o_barrier_event_valid         = barrier_event_valid_reg;
    assign o_barrier_event_opcode        = barrier_event_opcode_reg;
    assign o_barrier_event_source_node   = barrier_event_source_node_reg;
    assign o_barrier_event_error         = barrier_event_error_reg;
    assign o_barrier_event_job_id        = barrier_event_job_id_reg;
    assign o_barrier_event_value         = barrier_event_value_reg;
    assign o_barrier_event_frame_counts  = barrier_event_frame_counts_reg;
    assign o_host_out_frame_pulse        = host_out_frame_pulse_reg;
    assign o_rx_drop_count               = rx_drop_count_reg;
    assign o_tick_overrun_count          = tick_overrun_count_reg;
    // watchdog pulses are registered in the watchdogs; the queue-heal bit is a
    // decode of the queue count register (high for the single healing cycle)
    assign o_watchdog_events             = {ctrl_queue_corrupt, enumeration_watchdog_expired, tick_watchdog_expired,
                                          tx_watchdog_expired, rx_watchdog_expired};

    // Combinational on purpose: TICK handshake with the barrier must see queue
    // space and the higher-priority pushes of the same cycle; low while the queue is held in TX_RESET
    assign o_barrier_tick_ready = IS_MASTER && !tx_in_reset && ctrl_queue_has_space && !execute_push && !done_push &&
                                !topology_push;

    // Combinational on purpose: the stream readies follow the selected consumer
    // (zero-latency AXI-Stream pass-through, no skid buffer)
    assign o_core_out_tready = (tx_state == TX_CORE_FRAME) ? i_tx_tready : discard_core_frame;
    assign o_host_in_tready  = IS_MASTER && ((tx_state == TX_HOST_FRAME) ? i_tx_tready : discard_host_frame);

    //! Combinational on purpose: TX merge mux, the selected source passes straight through to the router
    always_comb begin : tx_stream_mux
        o_tx_tdata  = '0;
        o_tx_tlast  = 1'b0;
        o_tx_tuser  = 1'b0;
        o_tx_tvalid = 1'b0;
        case (tx_state)
            TX_CTRL_REPLY: begin o_tx_tdata = ctrl_reply_data; o_tx_tlast = ctrl_reply_last; o_tx_tvalid = ctrl_reply_valid;     end
            TX_CORE_FRAME: begin
                o_tx_tdata = i_core_out_tdata;  o_tx_tlast = i_core_out_tlast;  o_tx_tvalid = i_core_out_tvalid;
                // core spikes / outputs are counted frames (lost-frame check)
                if (tx_first_beat && (core_out_header.ptype == PKT_SPIKE || core_out_header.ptype == PKT_OUT))
                    o_tx_tdata[56 + FLAG_COUNTED] = 1'b1;
            end
            TX_HOST_FRAME: begin
                o_tx_tdata = i_host_in_tdata;   o_tx_tlast = i_host_in_tlast;   o_tx_tvalid = host_in_valid_master;
                if (tx_first_beat) o_tx_tdata[56 + FLAG_COUNTED] = 1'b0;   // host frames are never counted
            end
            TX_TERMINATOR: begin o_tx_tlast = 1'b1; o_tx_tuser = 1'b1; o_tx_tvalid = 1'b1; end
            default: ;
        endcase
    end

    //! Combinational on purpose: RX demux, the router stream passes straight through to core / host / memory
    always_comb begin : rx_stream_demux
        o_rx_tready          = 1'b0;
        o_core_in_tdata      = i_rx_tdata;
        o_core_in_tlast      = i_rx_tlast;
        o_core_in_tuser      = i_rx_tuser;
        o_core_in_tvalid     = 1'b0;
        o_host_out_tdata     = i_rx_tdata;
        o_host_out_tlast     = i_rx_tlast;
        o_host_out_tuser     = i_rx_tuser;
        o_host_out_tvalid    = 1'b0;
        o_weight_write_valid = 1'b0;
        o_weight_write_data  = i_rx_tdata;
        case (rx_state)
            RX_EXPECT_HEADER: if (i_rx_tvalid && !enumeration_request) begin
                // spikes / outputs keep their header: not consumed here
                if (i_rx_tuser || !((rx_header.ptype == PKT_SPIKE) || (rx_header.ptype == PKT_OUT && IS_MASTER)))
                    o_rx_tready = 1'b1;
            end
            RX_TO_CORE: begin o_core_in_tvalid  = i_rx_tvalid; o_rx_tready = i_core_in_tready;  end
            RX_TO_HOST: begin o_host_out_tvalid = i_rx_tvalid; o_rx_tready = i_host_out_tready; end
            RX_CORE_TERMINATOR: begin
                o_core_in_tdata = '0; o_core_in_tlast = 1'b1; o_core_in_tuser = 1'b1; o_core_in_tvalid = 1'b1;
            end
            RX_HOST_TERMINATOR: begin
                o_host_out_tdata = '0; o_host_out_tlast = 1'b1; o_host_out_tuser = 1'b1; o_host_out_tvalid = 1'b1;
            end
            RX_DROP_FRAME, RX_WEIGHT_ADDR, RX_CTRL_PAYLOAD: o_rx_tready = 1'b1;
            RX_WEIGHT_DATA: begin
                o_weight_write_valid = i_rx_tvalid && !i_rx_tuser;
                o_rx_tready          = i_rx_tuser ? 1'b1 : i_weight_write_ready;
            end
            default: ;
        endcase
    end
endmodule
