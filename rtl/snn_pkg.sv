// ---------------------------------------------------------------------------
// snn_pkg - shared types for the multi-FPGA SNN fabric
// ---------------------------------------------------------------------------
//! Shared types, packet format and opcodes of the multi-FPGA SNN fabric.
//!
//! Inter-FPGA packet format. Every frame is a sequence of 64-bit beats:
//!   beat 0      : header (snn_hdr_t)
//!   beats 1..LEN: payload
//!
//!   [63:60] ptype  packet type (packet_type_e)
//!   [59:56] flags  FLAG_HOP / FLAG_PERSISTENT / FLAG_COUNTED, bit 3 reserved (send 0)
//!   [55:48] dst    destination node ID (NODE_BROADCAST = broadcast)
//!   [47:40] src    source node ID
//!   [39:32] len    payload beats after the header (0..255)
//!   [31:0]  arg    type-specific (sequence no., opcode, tag, credit count)
//!
//! PKT_CREDIT is link-local: generated and consumed inside snn_link_bridge,
//! never sent by user logic.
//!
//! Error marking on streams: tuser=1 on a beat with tlast=1 means the frame
//! was cut short (link loss or watchdog) and must be discarded. Across a
//! link it is carried as tkeep != 8'hFF on the last beat.
package snn_pkg;

    // ---------------- Packet types ----------------
    //! Packet type, header bits [63:60]
    typedef enum logic [3:0] {
        PKT_SPIKE  = 4'h1,   //! AER spike events between neuron cores
        PKT_WR     = 4'h2,   //! remote write: beat 1 = byte address, then data
        PKT_RDREQ  = 4'h3,   //! remote read request (reserved)
        PKT_RDRSP  = 4'h4,   //! remote read response (reserved)
        PKT_CTRL   = 4'h5,   //! control message, see ctrl_opcode_e
        PKT_OUT    = 4'h6,   //! network output spikes, delivered to the host
        PKT_CREDIT = 4'hF    //! link flow control (link-local)
    } packet_type_e;

    // ---------------- Header flags ----------------
    //! Hop-local flag bit index in header.flags: a frame from a link always
    //! goes to the local port; a frame from local is sent out of the physical
    //! port number in dst (1 = A, 2 = B). Used for enumeration before IDs exist.
    localparam int FLAG_HOP = 0;

    //! Persistent-spike flag bit index in header.flags (PKT_SPIKE only): the
    //! spikes are a static input (e.g. an image) that is added to the targets'
    //! input current in EVERY timestep until the core state is cleared
    //! (CORE_REG_CONTROL). Send them while the network is stopped.
    localparam int FLAG_PERSISTENT = 1;

    //! Counted-frame flag bit index in header.flags (PKT_SPIKE / PKT_OUT): set by the
    //! sending node controller on every frame a neuron core sends, cleared on host
    //! DMA frames. Only counted frames take part in the lost-frame check (DONE frame
    //! counts, see OP_DONE); host-injected input is the host's own business.
    localparam int FLAG_COUNTED = 2;

    // ---------------- Spike payload (PKT_SPIKE / PKT_OUT) ----------------
    //! header.arg = timestep the spikes were produced in (t). A neuron core adds
    //! spikes of timestep t to its input for timestep t+1 (one layer per timestep).
    //! Every payload beat carries two spike entries, [31:0] first, [63:32] second:
    //!   entry[31]   valid (0 = padding in the last beat)
    //!   entry[30:0] global ID of the neuron that fired
    localparam int SPIKE_ENTRY_VALID_BIT = 31;   //! valid bit of a spike entry
    localparam int SPIKES_PER_BEAT       = 2;    //! spike entries per 64-bit beat

    // ---------------- Neuron core memory map (PKT_WR byte addresses) ----------------
    //! snn_neuron_core is configured through the weight write port (PKT_WR
    //! frames): 64-bit words, byte address [2:0] ignored, region = address[27:24].
    //!
    //! Region 0, registers (word index = address[23:3]; unused indexes are ignored):
    //!   CORE_REG_CONTROL      write [0] = 1: clear the core state (membranes, accumulators,
    //!                         persistent input); weight_memory_idle stays low until done
    //!   CORE_REG_NEURONS      [31:0] global ID of local neuron 0, [47:32] local neuron count
    //!   CORE_REG_LIF          [31:0] threshold (signed, Q8: 256 = 1.0), [47:32] beta, Q15 (31130 = 0.95)
    //!   CORE_REG_DESTINATIONS [7:0] dst node of PKT_SPIKE frames (FF = broadcast),
    //!                         [15:8] dst node of PKT_OUT frames (0 = master/host)
    //!   CORE_REG_SPIKE_TARGETS  bit n = 1: node n (0..63) gets a unicast copy of every PKT_SPIKE frame
    //!                         (only the boards that host the next layer); 0 = one frame to the
    //!                         CORE_REG_DESTINATIONS dst (FF = broadcast to every board)
    //!   CORE_REG_PROJECTION + 2p     projection p word 0: [31:0] first source neuron ID, [63:32] source count
    //!   CORE_REG_PROJECTION + 2p + 1 projection p word 1: [31:0] weight base (weight index),
    //!                                [47:32] first target (local neuron), [63:48] target count
    //!   A spike from source s (first <= s < first + count) adds, for j = 0 .. target count-1,
    //!   weight[base + (s - first) * target count + j] to local neuron first target + j
    //!   (weights laid out by source neuron: one burst per spike).
    //! Region 1, neuron parameters (word index = local neuron):
    //!   [15:0] bias (signed Q8), [31:16] input scale (unsigned Q8, 256 = 1.0),
    //!   [32] output neuron: its spikes go to the host as PKT_OUT instead of PKT_SPIKE
    //!   input current = ((sum of weights of the spikes) * scale) >>> 8 + bias
    //! Region 2, weights (word index w): weights 4w .. 4w+3 (16-bit signed Q8, [15:0] first)
    localparam logic [3:0] CORE_REGION_REGISTERS = 4'h0;   //! address[27:24] of the core registers
    localparam logic [3:0] CORE_REGION_NEURONS   = 4'h1;   //! address[27:24] of the neuron parameters
    localparam logic [3:0] CORE_REGION_WEIGHTS   = 4'h2;   //! address[27:24] of the weights
    localparam int CORE_REG_CONTROL      = 0;               //! register word: control
    localparam int CORE_REG_NEURONS      = 1;               //! register word: neuron ID range
    localparam int CORE_REG_LIF          = 2;               //! register word: LIF parameters
    localparam int CORE_REG_DESTINATIONS = 3;               //! register word: frame destinations
    localparam int CORE_REG_SPIKE_TARGETS = 4;              //! register word: spike target node mask
    localparam int CORE_REG_PROJECTION   = 16;              //! register word: first projection word

    //! Byte address of a neuron core word: region, word index
    function automatic logic [63:0] core_address(input logic [3:0]  region,   // CORE_REGION_*
                                                 input logic [20:0] word);    // word index in the region
        return {36'd0, region, word, 3'b000};
    endfunction

    // ---------------- Router port numbers ----------------
    localparam logic [1:0] PORT_NONE  = 2'd0;   //! no port (same value as the local port index)
    localparam logic [1:0] PORT_LOCAL = 2'd0;   //! local (user logic) port
    localparam logic [1:0] PORT_A     = 2'd1;   //! link A
    localparam logic [1:0] PORT_B     = 2'd2;   //! link B

    // ---------------- Control messages ----------------
    // ptype = PKT_CTRL
    //   header.arg[31:24] = opcode, header.arg[23:0] = small parameter
    //   optional payload beat 1 = {job[31:0], value[31:0]}
    //   optional payload beat 2 = {value2[31:0], 32'h0}
    //! Control message opcode, header.arg[31:24] of a PKT_CTRL frame
    typedef enum logic [7:0] {
        OP_ENUM        = 8'h01,  //! HOP, master -> one side. param = {side, position}; forwarded with position+1
        OP_ENUM_DONE   = 8'h02,  //! end of a side -> master. param = {side, boards on that side}
        OP_SET_NUM     = 8'h03,  //! broadcast. param = {boards on side B, boards on side A}; every node derives its ID
        OP_JOB_ASSIGN  = 8'h04,  //! pay1 = {job, neurons_used} pay2 = {syn_used, 0}
        OP_JOB_RELEASE = 8'h05,  //! pay1 = {job, 0}
        OP_LOAD_END    = 8'h06,  //! pay1 = {job, 0}: all weights for this node sent
        OP_LOAD_ACK    = 8'h07,  //! node -> master, pay1 = {job, 0}
        OP_TICK        = 8'h08,  //! broadcast, pay1 = {job, timestep}
        OP_DONE        = 8'h09,  //! node -> master, pay1 = {job, timestep}, pay2 = frame counts (DONE_COUNT_*)
        OP_TOPO_CHANGE = 8'h0A,  //! daughter -> master: a link went up/down, re-enumerate
        OP_ENUM_START  = 8'hF0   //! internal to snn_node_controller, never on the wire
    } ctrl_opcode_e;

    //! LOAD_ACK / DONE: header.arg[CTRL_ERR_BIT] = 1 means "completed with an
    //! error" (aborted weight frame, memory watchdog, core watchdog)
    localparam int CTRL_ERR_BIT = 0;

    //! DONE(t) payload beat 2: counted frames (FLAG_COUNTED) of this node, 16 bits each,
    //! wrapping. The master compares them to catch a frame lost WHOLE (e.g. inside a
    //! link re-initialisation), which no other check can see:
    //!   [15:0]  frames received: counted PKT_SPIKE frames delivered complete to the core
    //!           between TICK(t-1) and TICK(t), i.e. the spikes of timestep t-1
    //!   [31:16] unicast PKT_SPIKE frames sent in timestep t
    //!   [47:32] broadcast PKT_SPIKE frames sent in timestep t (each reaches every node of the job)
    //!   [63:48] PKT_OUT frames sent in timestep t
    localparam int DONE_COUNT_RECEIVED  = 0;    //! LSB of the received-frames field
    localparam int DONE_COUNT_UNICAST   = 16;   //! LSB of the unicast-frames field
    localparam int DONE_COUNT_BROADCAST = 32;   //! LSB of the broadcast-frames field
    localparam int DONE_COUNT_OUTPUT    = 48;   //! LSB of the output-frames field

    // ---------------- Header ----------------
    //! Frame header (beat 0 of every frame)
    typedef struct packed {
        logic [3:0]  ptype;  //! packet type, compare against packet_type_e values
        logic [3:0]  flags;  //! bits FLAG_HOP, FLAG_PERSISTENT, FLAG_COUNTED; bit 3 reserved (0)
        logic [7:0]  dst;    //! destination node ID, NODE_BROADCAST = all
        logic [7:0]  src;    //! source node ID
        logic [7:0]  len;    //! payload beats after the header (0..255)
        logic [31:0] arg;    //! type-specific argument
    } snn_hdr_t;

    localparam logic [7:0] NODE_BROADCAST = 8'hFF;   //! broadcast destination node ID
    localparam logic [7:0] NODE_PENDING   = 8'hFE;   //! daughter ID between ENUM and SET_NUM (routes everything towards the master)

    //! Builds a header beat with flags = 0
    function automatic logic [63:0] mk_hdr(input logic [3:0]  ptype,   // packet type
                                           input logic [7:0]  dst,     // destination node ID
                                           input logic [7:0]  src,     // source node ID
                                           input logic [7:0]  len,     // payload beats
                                           input logic [31:0] arg);    // type-specific argument
        snn_hdr_t header;
        header.ptype = ptype;
        header.flags = 4'h0;
        header.dst   = dst;
        header.src   = src;
        header.len   = len;
        header.arg   = arg;
        return header;
    endfunction

    //! Builds a PKT_CTRL header beat: arg = {opcode, param}, flags[FLAG_HOP] = hop
    function automatic logic [63:0] mk_ctrl(input logic [7:0]  opcode,  // ctrl_opcode_e value
                                            input logic        hop,     // hop-local flag
                                            input logic [7:0]  dst,     // destination node ID
                                            input logic [7:0]  src,     // source node ID
                                            input logic [7:0]  len,     // payload beats
                                            input logic [23:0] param);  // opcode parameter
        snn_hdr_t header;
        header.ptype = PKT_CTRL;
        header.flags = {3'b000, hop};
        header.dst   = dst;
        header.src   = src;
        header.len   = len;
        header.arg   = {opcode, param};
        return header;
    endfunction

    // ---------------- Chain layout (master in the middle) ----------------
    //! The master sits anywhere in the chain. Its link A leads to "side A",
    //! its link B to "side B". Enumeration counts the boards on each side
    //! (side_a_count, side_b_count) and every node derives its ID from its
    //! side and position (1 = next to the master). IDs are sorted by distance
    //! from the master and alternate while both sides have boards:
    //!   side A: 1, 3, 5, ...   side B: 2, 4, 6, ...   (positions 1..min(a,b))
    //! then the longer side continues with consecutive IDs. Examples:
    //!   3 + 2 boards:  [5] [3] [1] (0) [2] [4]
    //!   4 + 1 boards:  [5] [4] [3] [1] (0) [2]
    //! IDs are always 0 .. num_nodes-1 with no gaps; at most 253 daughters.
    //!
    //! Control parameter layouts (header.arg[23:0]):
    //!   OP_ENUM, OP_ENUM_DONE: [7:0] position / count, [8] side (0 = A, 1 = B)
    //!   OP_SET_NUM           : [7:0] side_a_count, [15:8] side_b_count
    localparam logic SIDE_A = 1'b0;   //! side reached through the master's link A
    localparam logic SIDE_B = 1'b1;   //! side reached through the master's link B

    //! 2 x min(side_a_count, side_b_count): the IDs 1..this alternate between the sides
    function automatic logic [7:0] alternating_id_limit(input logic [7:0] side_a_count,   // boards on side A
                                                        input logic [7:0] side_b_count);  // boards on side B
        return (side_a_count < side_b_count) ? {side_a_count[6:0], 1'b0} : {side_b_count[6:0], 1'b0};
    endfunction

    //! Side of the master a (daughter) node ID is on
    function automatic logic side_of_node(input logic [7:0] id,             // daughter node ID (1 .. num_nodes-1)
                                          input logic [7:0] side_a_count,   // boards on side A
                                          input logic [7:0] side_b_count);  // boards on side B
        if (id <= alternating_id_limit(side_a_count, side_b_count)) return id[0] ? SIDE_A : SIDE_B;
        else                                                        return (side_b_count > side_a_count) ? SIDE_B : SIDE_A;
    endfunction

    //! Node ID of the board at (side, position); position 1 = next to the master
    function automatic logic [7:0] node_id_at(input logic       side,          // SIDE_A / SIDE_B
                                              input logic [7:0] position,      // 1 = next to the master
                                              input logic [7:0] side_a_count,  // boards on side A
                                              input logic [7:0] side_b_count); // boards on side B
        logic [7:0] paired_positions;   // positions that alternate (min of the two counts)
        paired_positions = (side_a_count < side_b_count) ? side_a_count : side_b_count;
        if (position <= paired_positions) return (side == SIDE_A) ? {position[6:0], 1'b0} - 8'd1 : {position[6:0], 1'b0};
        else                              return paired_positions + position;
    endfunction

    // ---------------- Router ----------------
    //! snn_chain_router per-input FSM states (in the package so tests can inject them)
    typedef enum logic [2:0] {
        ROUTER_INPUT_RESET,     //! held in reset (rst high); every per-input register cleared
        ROUTER_INPUT_IDLE,      //! waiting for a header
        ROUTER_INPUT_FORWARD,   //! copying beats to the owned outputs
        ROUTER_INPUT_ABORT,     //! sender stalled mid-frame: close owned outputs with an error beat
        ROUTER_INPUT_DISCARD    //! dropping the rest of the aborted frame
    } router_input_state_e;

    // ---------------- Allocator ----------------
    //! One row of the master's view of the system (used by snn_waterfall_allocator)
    typedef struct packed {
        logic        present;                 //! enumerated, links up, enabled
        logic [31:0] job;                     //! owning job, 0 = free
        logic [31:0] neurons_free;            //! neuron slots free
        logic [31:0] synapse_capacity;        //! weight capacity (entries)
        logic [31:0] synapses_used;           //! weights already resident
        logic [7:0]  fill_threshold_percent;  //! fill threshold in percent, e.g. 70
    } node_table_entry_t;

endpackage
