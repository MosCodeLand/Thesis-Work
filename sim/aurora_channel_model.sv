`timescale 1ns/1ps
//! aurora_channel_model - behavioural stand-in for ONE direction of an Aurora
//! 64B/66B framing-mode link, at the user-interface level only:
//!   * fixed latency of LATENCY_CYCLES user_clk cycles
//!   * tx_tready randomly low ~1/16 cycles (clock compensation / idles)
//!   * RX has no ready: beats arrive whether or not anyone can take them
//!   * tkeep is carried (the bridge uses it to mark aborted frames)
//!   * channel_up low flushes everything in flight
//! It does not model the GT/PCS. For hardware-accurate simulation, use the
//! real IP in near-end PMA loopback.
//! Test hook: set drop_spike_frames (hierarchically) to N and the next N
//! PKT_SPIKE frames vanish whole, header to tlast, with no error marker (what a
//! link re-initialisation can do to a frame in flight); dropped_spike_frames
//! counts them. Their credits are never returned (a few beats: harmless).
module aurora_channel_model #(
    parameter int LATENCY_CYCLES = 24,             //! user_clk cycles from tx to rx
    parameter int RANDOM_SEED    = 7               //! seed for the tx_tready pattern
)(
    input  logic        i_user_clk,                  //! PHY user clock
    input  logic        i_channel_up,                //! link up; low flushes everything in flight
    input  logic [63:0] i_tx_tdata,                  //! sending side: beat data
    input  logic [7:0]  i_tx_tkeep,                  //! sending side: byte keep
    input  logic        i_tx_tlast,                  //! sending side: last beat of the frame
    input  logic        i_tx_tvalid,                 //! sending side: beat valid
    output logic        o_tx_tready,                 //! sending side: channel takes the beat
    output logic [63:0] o_rx_tdata,                  //! receiving side: beat data
    output logic [7:0]  o_rx_tkeep,                  //! receiving side: byte keep
    output logic        o_rx_tlast,                  //! receiving side: last beat of the frame
    output logic        o_rx_tvalid                  //! receiving side: beat valid (no ready)
);
    logic [63:0] pipeline_data  [LATENCY_CYCLES];  //! in-flight beat data
    logic [7:0]  pipeline_keep  [LATENCY_CYCLES];  //! in-flight byte keep
    logic        pipeline_last  [LATENCY_CYCLES];  //! in-flight last flags
    logic        pipeline_valid [LATENCY_CYCLES];  //! in-flight valid flags
    integer      random_state;                     //! $random state for tx_tready
    int          drop_spike_frames   = 0;          //! test hook: whole PKT_SPIKE frames still to swallow
    int          dropped_spike_frames = 0;         //! frames swallowed so far
    bit          in_frame            = 0;          //! the next accepted beat is not a header
    bit          dropping            = 0;          //! the frame being accepted is swallowed

    initial begin
        random_state = RANDOM_SEED;
        o_tx_tready    = 1'b0;
        for (int i = 0; i < LATENCY_CYCLES; i++) begin
            pipeline_data[i] = '0; pipeline_keep[i] = 8'hFF; pipeline_last[i] = 1'b0; pipeline_valid[i] = 1'b0;
        end
    end

    assign o_rx_tdata  = pipeline_data[LATENCY_CYCLES-1];
    assign o_rx_tkeep  = pipeline_keep[LATENCY_CYCLES-1];
    assign o_rx_tlast  = pipeline_last[LATENCY_CYCLES-1];
    assign o_rx_tvalid = pipeline_valid[LATENCY_CYCLES-1] & i_channel_up;

    //! Delay line: shifts beats towards rx, drops them while the channel is down; random tx_tready
    always @(posedge i_user_clk) begin : delay_line
        for (int i = LATENCY_CYCLES - 1; i > 0; i--) begin
            pipeline_data[i]  <= pipeline_data[i-1];
            pipeline_keep[i]  <= pipeline_keep[i-1];
            pipeline_last[i]  <= pipeline_last[i-1];
            pipeline_valid[i] <= pipeline_valid[i-1] & i_channel_up;
        end
        pipeline_data[0]  <= i_tx_tdata;
        pipeline_keep[0]  <= i_tx_tkeep;
        pipeline_last[0]  <= i_tx_tlast;
        if (i_tx_tvalid && o_tx_tready && i_channel_up) begin
            if (!in_frame && i_tx_tdata[63:60] == 4'h1 && drop_spike_frames > 0) begin   // PKT_SPIKE header
                dropping = 1;
                drop_spike_frames--;
                dropped_spike_frames++;
            end
            pipeline_valid[0] <= !dropping;
            in_frame = !i_tx_tlast;
            if (i_tx_tlast) dropping = 0;
        end else begin
            pipeline_valid[0] <= 1'b0;
        end
        o_tx_tready         <= i_channel_up && (({$random(random_state)} % 16) != 0);
    end
endmodule
