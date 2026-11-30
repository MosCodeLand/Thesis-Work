/*
 * snn_host.h - A53 host library for the multi-FPGA SNN fabric (master board).
 *
 * Talks to the master's PL through two things only:
 *   - the barrier registers (AXI-Lite, snn_barrier_master: s_axi_bar), and
 *   - the host DMA stream into the network (AXI DMA MM2S -> host_in): 64-bit beats.
 * Both are reached through snn_hal_t, so the same code runs on the A53 (Linux UIO /
 * bare metal) and on a PC against the simulation (sw/snn_host/sim: records a command
 * file that sim/tb_snn_system_mnist.sv replays).
 *
 * Packet format and the neuron-core memory map mirror rtl/snn_pkg.sv; keep them in sync.
 */
#ifndef SNN_HOST_H
#define SNN_HOST_H

#include <stddef.h>
#include <stdint.h>

/* ---------------- packet format (rtl/snn_pkg.sv) ---------------- */
enum snn_packet_type { SNN_PKT_SPIKE = 0x1, SNN_PKT_WR = 0x2, SNN_PKT_CTRL = 0x5, SNN_PKT_OUT = 0x6 };
enum snn_ctrl_opcode { SNN_OP_JOB_ASSIGN = 0x04, SNN_OP_JOB_RELEASE = 0x05, SNN_OP_LOAD_END = 0x06 };
#define SNN_NODE_BROADCAST     0xFFu
#define SNN_FLAG_PERSISTENT    1          /* header.flags bit: static input, added every timestep */
#define SNN_FLAG_COUNTED       2          /* header.flags bit: set by the hardware on core frames (lost-frame
                                             check); the master clears it on host frames, never set it */
#define SNN_SPIKE_VALID        0x80000000u
#define SNN_MAX_PAYLOAD_BEATS  255
#define SNN_SPIKES_PER_FRAME   (2 * SNN_MAX_PAYLOAD_BEATS)

/* header: [63:60] type [59:56] flags [55:48] dst [47:40] src [39:32] len [31:0] arg */
uint64_t snn_header(unsigned type, unsigned flags, unsigned dst, unsigned src, unsigned len, uint32_t arg);
uint64_t snn_ctrl_header(unsigned opcode, unsigned dst, unsigned len, uint32_t param);

/* ---------------- neuron core memory map (PKT_WR byte addresses) ---------------- */
#define SNN_CORE_REGION_REGISTERS 0x0u
#define SNN_CORE_REGION_NEURONS   0x1u
#define SNN_CORE_REGION_WEIGHTS   0x2u
#define SNN_CORE_REG_CONTROL      0u
#define SNN_CORE_REG_NEURONS      1u
#define SNN_CORE_REG_LIF          2u
#define SNN_CORE_REG_DESTINATIONS 3u
#define SNN_CORE_REG_SPIKE_TARGETS 4u
#define SNN_CORE_REG_PROJECTION   16u
uint64_t snn_core_address(unsigned region, uint32_t word);

/* ---------------- barrier registers (snn_barrier_master) ---------------- */
#define SNN_BAR_CTRL          0x00u   /* [0] arm_load [1] start [2] abort [3] continue, RW [8] step_mode
                                         [9] frame_check_off */
#define SNN_BAR_JOB_ID        0x04u
#define SNN_BAR_NODES_IN_JOB  0x08u
#define SNN_BAR_NUM_TIMESTEPS 0x0Cu
#define SNN_BAR_TIMEOUT       0x10u
#define SNN_BAR_STATUS        0x14u   /* [0] loading [1] loaded [2] running [3] finished [4] paused, [13:8] errors (W1C) */
#define SNN_BAR_CUR_T         0x18u
#define SNN_BAR_FAIL_SRC      0x30u
#define SNN_BAR_FRAME_CHECK   0x34u   /* last lost-frame check: [15:0] spike frames expected, [31:16] received */
#define SNN_BAR_OUT_FRAMES    0x38u   /* this run: [15:0] PKT_OUT frames sent, [31:16] delivered to the host */
#define SNN_STATUS_LOADED     (1u << 1)
#define SNN_STATUS_RUNNING    (1u << 2)
#define SNN_STATUS_FINISHED   (1u << 3)
#define SNN_STATUS_TIMEOUT    (1u << 9)
#define SNN_STATUS_FRAME_LOSS (1u << 13)  /* a spike / output frame was lost: sent != received */
#define SNN_STATUS_ERRORS     0x3F00u

/* ---------------- hardware abstraction ---------------- */
typedef struct snn_hal {
    void *context;
    void     (*reg_write)(void *context, uint32_t offset, uint32_t value);     /* barrier register write */
    uint32_t (*reg_read)(void *context, uint32_t offset);                      /* barrier register read */
    /* sends one frame (header included) on the host DMA stream; the last beat carries tlast */
    int      (*send_frame)(void *context, const uint64_t *beats, size_t count);
    /* waits until (STATUS & mask) != 0; NULL = poll reg_read. Returns the last STATUS read, 0 on timeout */
    uint32_t (*wait_status)(void *context, uint32_t mask, unsigned max_polls);
    /* drops whatever the host DMA stream received since the last call (outputs of a failed
       attempt, see snn_infer_static_retry); NULL = nothing to drop */
    void     (*discard_output)(void *context);
} snn_hal_t;

/* one PKT_WR word of a node's load image */
typedef struct snn_write {
    uint64_t address;
    uint64_t data;
} snn_write_t;

/* ---------------- operations ---------------- */
enum snn_result { SNN_OK = 0, SNN_ERR_IO = -1, SNN_ERR_TIMEOUT = -2, SNN_ERR_HARDWARE = -3, SNN_ERR_ARGUMENT = -4 };

uint32_t snn_wait_status(const snn_hal_t *hal, uint32_t mask, unsigned max_polls);

/* barrier: job id, boards in the job, timesteps per run, watchdog (cycles, 0 = off), then arm the load */
int snn_job_begin_load(const snn_hal_t *hal, uint32_t job, uint32_t nodes, uint32_t timesteps, uint32_t timeout_cycles);
/* JOB_ASSIGN, the node's PKT_WR image (consecutive addresses grouped into frames), LOAD_END */
int snn_load_node(const snn_hal_t *hal, unsigned node, uint32_t job, uint32_t neurons, uint32_t synapses,
                  const snn_write_t *writes, size_t count);
/* waits for STATUS.loaded (every node acknowledged its weights) */
int snn_wait_loaded(const snn_hal_t *hal, unsigned max_polls);

/* clears membranes / accumulators / persistent input of one core (spikes received before it are discarded) */
int snn_clear_core(const snn_hal_t *hal, unsigned node);
/* static input: spike frames with the persistent flag (added every timestep until the next clear) */
int snn_send_persistent_spikes(const snn_hal_t *hal, unsigned dst, const uint32_t *neuron_ids, size_t count);
/* CTRL.start and wait for STATUS.finished; SNN_ERR_HARDWARE if an error bit is set */
int snn_run(const snn_hal_t *hal, unsigned max_polls);

/* one inference of a static input: clear every core, send the input, run */
int snn_infer_static(const snn_hal_t *hal, unsigned nodes, const uint32_t *input_ids, size_t input_count,
                     unsigned max_polls);

/* after a failed run: CTRL.abort, then clear every STATUS error bit */
void snn_recover(const snn_hal_t *hal);

/* snn_infer_static with the lost-frame policy: a run that ends with err_frame_loss or a timeout
   (transient link trouble) is recovered (snn_recover, hal->discard_output) and the whole image is
   run again, up to max_attempts times. Other errors are returned at once. *attempts (may be NULL)
   receives the number of runs started. */
int snn_infer_static_retry(const snn_hal_t *hal, unsigned nodes, const uint32_t *input_ids, size_t input_count,
                           unsigned max_polls, unsigned max_attempts, unsigned *attempts);

/* adds the PKT_OUT spikes in a host_out buffer (whole frames) to counts[id - first_id], ids outside ignored */
size_t snn_count_output_spikes(const uint64_t *beats, size_t count, uint32_t first_id, uint32_t *counts,
                               size_t count_size);

/* reads a load image as written by snn/SNNPY/make_core_vectors.py (core_load_node<k>.hex):
   one line "<address 16 hex><data 16 hex>" per word, ending with an all-F line.
   Returns the number of words (malloc'd array in *writes), or a negative snn_result. */
long snn_read_load_image(const char *path, snn_write_t **writes);

#endif
