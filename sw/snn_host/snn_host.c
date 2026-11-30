/*
 * snn_host.c - A53 host library for the multi-FPGA SNN fabric. See snn_host.h.
 */
#include "snn_host.h"

#include <stdio.h>
#include <stdlib.h>
#include <string.h>

/* ---------------- packets ---------------- */
uint64_t snn_header(unsigned type, unsigned flags, unsigned dst, unsigned src, unsigned len, uint32_t arg)
{
    return ((uint64_t)(type & 0xF) << 60) | ((uint64_t)(flags & 0xF) << 56) | ((uint64_t)(dst & 0xFF) << 48) |
           ((uint64_t)(src & 0xFF) << 40) | ((uint64_t)(len & 0xFF) << 32) | arg;
}

uint64_t snn_ctrl_header(unsigned opcode, unsigned dst, unsigned len, uint32_t param)
{
    return snn_header(SNN_PKT_CTRL, 0, dst, 0, len, ((uint32_t)(opcode & 0xFF) << 24) | (param & 0xFFFFFF));
}

uint64_t snn_core_address(unsigned region, uint32_t word)
{
    return ((uint64_t)(region & 0xF) << 24) | ((uint64_t)(word & 0x1FFFFF) << 3);
}

/* ---------------- barrier ---------------- */
uint32_t snn_wait_status(const snn_hal_t *hal, uint32_t mask, unsigned max_polls)
{
    if (hal->wait_status)
        return hal->wait_status(hal->context, mask, max_polls);
    for (unsigned poll = 0; poll < max_polls; poll++) {
        uint32_t status = hal->reg_read(hal->context, SNN_BAR_STATUS);
        if (status & mask)
            return status;
    }
    return 0;
}

int snn_job_begin_load(const snn_hal_t *hal, uint32_t job, uint32_t nodes, uint32_t timesteps, uint32_t timeout_cycles)
{
    if (!hal || nodes == 0)
        return SNN_ERR_ARGUMENT;
    hal->reg_write(hal->context, SNN_BAR_JOB_ID, job);
    hal->reg_write(hal->context, SNN_BAR_NODES_IN_JOB, nodes);
    hal->reg_write(hal->context, SNN_BAR_NUM_TIMESTEPS, timesteps);
    hal->reg_write(hal->context, SNN_BAR_TIMEOUT, timeout_cycles);
    hal->reg_write(hal->context, SNN_BAR_STATUS, SNN_STATUS_ERRORS);   /* clear old error bits (W1C) */
    hal->reg_write(hal->context, SNN_BAR_CTRL, 0x1);                   /* arm_load */
    return SNN_OK;
}

static int send_ctrl(const snn_hal_t *hal, unsigned opcode, unsigned dst, uint64_t word0, uint64_t word1, unsigned len)
{
    uint64_t frame[3] = {snn_ctrl_header(opcode, dst, len, 0), word0, word1};
    return hal->send_frame(hal->context, frame, 1 + len) ? SNN_ERR_IO : SNN_OK;
}

int snn_load_node(const snn_hal_t *hal, unsigned node, uint32_t job, uint32_t neurons, uint32_t synapses,
                  const snn_write_t *writes, size_t count)
{
    uint64_t frame[2 + SNN_MAX_PAYLOAD_BEATS];
    if (send_ctrl(hal, SNN_OP_JOB_ASSIGN, node, ((uint64_t)job << 32) | neurons, (uint64_t)synapses << 32, 2))
        return SNN_ERR_IO;
    /* PKT_WR: beat 1 = byte address, then data at +8 per beat; group runs of consecutive addresses */
    for (size_t index = 0; index < count;) {
        size_t run = 1;
        while (run < SNN_MAX_PAYLOAD_BEATS - 1 && index + run < count &&
               writes[index + run].address == writes[index].address + 8 * run)
            run++;
        frame[0] = snn_header(SNN_PKT_WR, 0, node, 0, (unsigned)(run + 1), 0);
        frame[1] = writes[index].address;
        for (size_t k = 0; k < run; k++)
            frame[2 + k] = writes[index + k].data;
        if (hal->send_frame(hal->context, frame, run + 2))
            return SNN_ERR_IO;
        index += run;
    }
    return send_ctrl(hal, SNN_OP_LOAD_END, node, (uint64_t)job << 32, 0, 1);
}

int snn_wait_loaded(const snn_hal_t *hal, unsigned max_polls)
{
    uint32_t status = snn_wait_status(hal, SNN_STATUS_LOADED, max_polls);
    if (!status)
        return SNN_ERR_TIMEOUT;
    return (status & SNN_STATUS_ERRORS) ? SNN_ERR_HARDWARE : SNN_OK;
}

/* ---------------- run time ---------------- */
int snn_clear_core(const snn_hal_t *hal, unsigned node)
{
    uint64_t frame[3] = {snn_header(SNN_PKT_WR, 0, node, 0, 2, 0),
                         snn_core_address(SNN_CORE_REGION_REGISTERS, SNN_CORE_REG_CONTROL), 1};
    return hal->send_frame(hal->context, frame, 3) ? SNN_ERR_IO : SNN_OK;
}

int snn_send_persistent_spikes(const snn_hal_t *hal, unsigned dst, const uint32_t *neuron_ids, size_t count)
{
    uint64_t frame[1 + SNN_MAX_PAYLOAD_BEATS];
    for (size_t sent = 0; sent < count;) {
        size_t spikes = count - sent > SNN_SPIKES_PER_FRAME ? SNN_SPIKES_PER_FRAME : count - sent;
        size_t beats = (spikes + 1) / 2;
        frame[0] = snn_header(SNN_PKT_SPIKE, 1u << SNN_FLAG_PERSISTENT, dst, 0, (unsigned)beats, 0);
        for (size_t beat = 0; beat < beats; beat++) {
            uint64_t low = SNN_SPIKE_VALID | (neuron_ids[sent + 2 * beat] & 0x7FFFFFFFu);
            uint64_t high = 2 * beat + 1 < spikes ? (SNN_SPIKE_VALID | (neuron_ids[sent + 2 * beat + 1] & 0x7FFFFFFFu)) : 0;
            frame[1 + beat] = (high << 32) | low;
        }
        if (hal->send_frame(hal->context, frame, beats + 1))
            return SNN_ERR_IO;
        sent += spikes;
    }
    return SNN_OK;
}

int snn_run(const snn_hal_t *hal, unsigned max_polls)
{
    hal->reg_write(hal->context, SNN_BAR_CTRL, 0x2);   /* start (clears STATUS.finished) */
    uint32_t status = snn_wait_status(hal, SNN_STATUS_FINISHED | SNN_STATUS_ERRORS, max_polls);
    if (!status)
        return SNN_ERR_TIMEOUT;
    return (status & SNN_STATUS_ERRORS) ? SNN_ERR_HARDWARE : SNN_OK;
}

int snn_infer_static(const snn_hal_t *hal, unsigned nodes, const uint32_t *input_ids, size_t input_count,
                     unsigned max_polls)
{
    for (unsigned node = 0; node < nodes; node++)
        if (snn_clear_core(hal, node))
            return SNN_ERR_IO;
    if (snn_send_persistent_spikes(hal, SNN_NODE_BROADCAST, input_ids, input_count))
        return SNN_ERR_IO;
    return snn_run(hal, max_polls);
}

void snn_recover(const snn_hal_t *hal)
{
    hal->reg_write(hal->context, SNN_BAR_CTRL, 0x4);                 /* abort whatever is left */
    hal->reg_write(hal->context, SNN_BAR_STATUS, SNN_STATUS_ERRORS);  /* W1C every error */
}

int snn_infer_static_retry(const snn_hal_t *hal, unsigned nodes, const uint32_t *input_ids, size_t input_count,
                           unsigned max_polls, unsigned max_attempts, unsigned *attempts)
{
    int result = SNN_ERR_ARGUMENT;
    unsigned attempt = 0;
    while (attempt < max_attempts) {
        attempt++;
        result = snn_infer_static(hal, nodes, input_ids, input_count, max_polls);
        if (result == SNN_OK || result == SNN_ERR_IO)
            break;
        if (result == SNN_ERR_HARDWARE) {
            uint32_t status = hal->reg_read(hal->context, SNN_BAR_STATUS);
            if (!(status & (SNN_STATUS_FRAME_LOSS | SNN_STATUS_TIMEOUT)))
                break;                                   /* not transient (node failure, bad load, ...) */
        }
        snn_recover(hal);                                /* lost frame or timeout: run the image again */
        if (hal->discard_output)
            hal->discard_output(hal->context);
    }
    if (attempts)
        *attempts = attempt;
    return result;
}

/* ---------------- results ---------------- */
size_t snn_count_output_spikes(const uint64_t *beats, size_t count, uint32_t first_id, uint32_t *counts,
                               size_t count_size)
{
    size_t total = 0;
    for (size_t index = 0; index < count;) {
        uint64_t header = beats[index];
        unsigned type = (unsigned)(header >> 60) & 0xF;
        size_t len = (size_t)(header >> 32) & 0xFF;
        for (size_t beat = 1; beat <= len && index + beat < count; beat++) {
            for (int half = 0; half < 2 && type == SNN_PKT_OUT; half++) {
                uint32_t entry = (uint32_t)(beats[index + beat] >> (32 * half));
                uint32_t id = entry & 0x7FFFFFFFu;
                if ((entry & SNN_SPIKE_VALID) && id >= first_id && id - first_id < count_size) {
                    counts[id - first_id]++;
                    total++;
                }
            }
        }
        index += 1 + len;
    }
    return total;
}

/* ---------------- load images ---------------- */
static int parse_hex64(const char *text, uint64_t *value)
{
    uint64_t result = 0;
    for (int digit = 0; digit < 16; digit++) {
        char c = text[digit];
        unsigned nibble;
        if (c >= '0' && c <= '9')      nibble = (unsigned)(c - '0');
        else if (c >= 'a' && c <= 'f') nibble = (unsigned)(c - 'a' + 10);
        else if (c >= 'A' && c <= 'F') nibble = (unsigned)(c - 'A' + 10);
        else return -1;
        result = (result << 4) | nibble;
    }
    *value = result;
    return 0;
}

long snn_read_load_image(const char *path, snn_write_t **writes)
{
    FILE *file = fopen(path, "r");
    if (!file)
        return SNN_ERR_IO;
    size_t capacity = 4096, count = 0;
    snn_write_t *list = malloc(capacity * sizeof *list);
    char line[128];
    while (list && fgets(line, sizeof line, file)) {
        uint64_t address, data;
        if (strlen(line) < 32 || parse_hex64(line, &address) || parse_hex64(line + 16, &data))
            continue;
        if (address == UINT64_MAX && data == UINT64_MAX)
            break;                                           /* sentinel */
        if (count == capacity) {
            snn_write_t *grown = realloc(list, 2 * capacity * sizeof *list);
            if (!grown) { free(list); list = NULL; break; }
            list = grown;
            capacity *= 2;
        }
        list[count].address = address;
        list[count].data = data;
        count++;
    }
    fclose(file);
    if (!list)
        return SNN_ERR_IO;
    *writes = list;
    return (long)count;
}
