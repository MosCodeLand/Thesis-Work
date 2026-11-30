/*
 * snn_host_record.c - runs the A53 MNIST flow of snn_host against a recording HAL.
 *
 * Every barrier register write, status wait and host DMA frame becomes one line of a
 * command file that sim/tb_snn_system_mnist.sv replays (+HOST_SCRIPT=<file>), so the
 * real host code drives the simulated 3-FPGA system:
 *   W <offset hex> <value hex>        barrier register write (AXI-Lite)
 *   S <mask hex> <max polls>          poll STATUS until (STATUS & mask) != 0
 *   F <beats>                         a host DMA frame, followed by one 16-hex-digit line per beat
 *   R <image>                         testbench: start counting output spikes for this image
 *   C <image>                         testbench: compare the counts with the golden model
 *
 * Usage: snn_host_record <vectors dir> <command file> [images] [nodes]
 *        (vectors from snn/SNNPY/make_core_vectors.py --partition three)
 */
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "../snn_host.h"

#define TIMESTEPS   25
#define MAX_POLLS   20000
#define MAX_PIXELS  784

static void record_write(void *context, uint32_t offset, uint32_t value)
{
    fprintf((FILE *)context, "W %02x %08x\n", offset, value);
}

static uint32_t record_read(void *context, uint32_t offset)
{
    (void)context; (void)offset;
    return 0;   /* the recorder cannot read; status waits go through record_wait_status */
}

static int record_frame(void *context, const uint64_t *beats, size_t count)
{
    FILE *file = context;
    fprintf(file, "F %zu\n", count);
    for (size_t beat = 0; beat < count; beat++)
        fprintf(file, "%016llx\n", (unsigned long long)beats[beat]);
    return 0;
}

static uint32_t record_wait_status(void *context, uint32_t mask, unsigned max_polls)
{
    fprintf((FILE *)context, "S %08x %u\n", mask, max_polls);
    return mask & ~SNN_STATUS_ERRORS ? mask & ~SNN_STATUS_ERRORS : mask;   /* the testbench checks the real value */
}

int main(int argc, char **argv)
{
    if (argc < 3) {
        fprintf(stderr, "usage: %s <vectors dir> <command file> [images] [nodes]\n", argv[0]);
        return 2;
    }
    const char *vectors = argv[1];
    int images = argc > 3 ? atoi(argv[3]) : 3;
    unsigned nodes = argc > 4 ? (unsigned)atoi(argv[4]) : 3;
    FILE *out = fopen(argv[2], "w");
    if (!out) { perror(argv[2]); return 1; }
    snn_hal_t hal = {out, record_write, record_read, record_frame, record_wait_status, NULL};
    char path[1024];

    /* ---- load the job: every node's image ---- */
    snn_job_begin_load(&hal, 1, nodes, TIMESTEPS, 4000000);
    for (unsigned node = 0; node < nodes; node++) {
        snn_write_t *writes;
        snprintf(path, sizeof path, "%s/core_load_node%u.hex", vectors, node);
        long count = snn_read_load_image(path, &writes);
        if (count < 0) { fprintf(stderr, "cannot read %s\n", path); return 1; }
        if (snn_load_node(&hal, node, 1, 64, 65536, writes, (size_t)count)) return 1;
        free(writes);
    }
    if (snn_wait_loaded(&hal, MAX_POLLS)) return 1;

    /* ---- inference: input_spikes.hex = per image: count, then the active pixel IDs ---- */
    snprintf(path, sizeof path, "%s/input_spikes.hex", vectors);
    FILE *inputs = fopen(path, "r");
    if (!inputs) { perror(path); return 1; }
    for (int image = 0; image < images; image++) {
        unsigned count;
        uint32_t ids[MAX_PIXELS];
        if (fscanf(inputs, "%x", &count) != 1 || count > MAX_PIXELS) { fprintf(stderr, "bad input file\n"); return 1; }
        for (unsigned k = 0; k < count; k++)
            if (fscanf(inputs, "%x", &ids[k]) != 1) { fprintf(stderr, "bad input file\n"); return 1; }
        fprintf(out, "R %d\n", image);
        if (snn_infer_static(&hal, nodes, ids, count, MAX_POLLS)) return 1;
        fprintf(out, "C %d\n", image);
    }
    fclose(inputs);
    fclose(out);
    printf("recorded %d images for %u nodes into %s\n", images, nodes, argv[2]);
    return 0;
}
