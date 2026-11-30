"""Build simulation vectors and bit-exact golden results for the SNN neuron core.

Writes, into --output-dir (default snn/SNNTB/mnist_vectors):
  core_load_node<k>.hex   PKT_WR image of node k: one 128-bit word {address[63:0], data[63:0]} per line,
                          ending with an all-F sentinel line (memory map: rtl/snn_pkg.sv, CORE_REGION_*)
  input_spikes.hex        per image: active-pixel count, then the active pixel IDs (32-bit words)
  golden_pipelined.hex    per image: 10 class spike counts (16-bit), fabric semantics:
                          layer 2 at timestep t sees layer-1 spikes of timestep t-1 (snn_neuron_core)
  golden_same_timestep.hex per image: 10 class spike counts, layer 2 sees layer 1 of the same timestep
                          (snn_mnist_top, mnist_fixed_point_validate.py)
  labels.hex              per image: true label
  vectors_info.txt        sizes and accuracies

Global neuron IDs: pixels 0..783, hidden 784..911, outputs 912..921.
Partitions (--partition): "single"  one node holds the whole network;
                          "three"   node 0 hidden 0..63, node 1 hidden 64..127, node 2 the 10 outputs.
"""

import argparse
from pathlib import Path

import numpy as np

from mnist_fixed_point_validate import BETA_Q15, THRESHOLD, read_hex_signed, read_idx_images, read_idx_labels

from data_location import DATA_DIR, MNIST_RAW  # noqa: F401

HERE = Path(__file__).resolve().parent.parent
INPUTS, HIDDEN, OUTPUTS = 784, 128, 10
HIDDEN_FIRST_ID, OUTPUT_FIRST_ID = INPUTS, INPUTS + HIDDEN
LAYER1_SCALE_Q8, LAYER2_SCALE_Q8 = 13, 256

REGION_REGISTERS, REGION_NEURONS, REGION_WEIGHTS = 0x0, 0x1, 0x2
REG_NEURONS, REG_LIF, REG_DESTINATIONS, REG_SPIKE_TARGETS, REG_PROJECTION = 1, 2, 3, 4, 16


def core_address(region, word):
    return (region << 24) | (word << 3)


def lif(membrane, current):
    """One LIF update, int64 arithmetic with int32 wrap, exactly like snn_lif_neuron."""
    decayed = ((membrane.astype(np.int64) * BETA_Q15) >> 15).astype(np.int32)
    candidate = (decayed.astype(np.int64) + current).astype(np.int32)
    spikes = candidate >= THRESHOLD
    return spikes, np.where(spikes, candidate - THRESHOLD, candidate).astype(np.int32)


def scaled_current(weight_sum, scale_q8, bias):
    return (((weight_sum.astype(np.int64) * scale_q8) >> 8).astype(np.int32) + bias).astype(np.int32)


def simulate(pixels, w1, b1, w2, b2, timesteps, pipelined):
    """Class spike counts for a batch of binary images."""
    count = pixels.shape[0]
    mem1 = np.zeros((count, HIDDEN), np.int32)
    mem2 = np.zeros((count, OUTPUTS), np.int32)
    previous_spikes1 = np.zeros((count, HIDDEN), np.int32)
    class_counts = np.zeros((count, OUTPUTS), np.int32)
    current1 = scaled_current(pixels.astype(np.int64) @ w1.T.astype(np.int64), LAYER1_SCALE_Q8, b1)
    for _ in range(timesteps):
        spikes1, mem1 = lif(mem1, current1)
        layer2_input = previous_spikes1 if pipelined else spikes1.astype(np.int32)
        current2 = scaled_current(layer2_input.astype(np.int64) @ w2.T.astype(np.int64), LAYER2_SCALE_Q8, b2)
        spikes2, mem2 = lif(mem2, current2)
        class_counts += spikes2
        previous_spikes1 = spikes1.astype(np.int32)
    return class_counts


def node_image(segments, w1, b1, w2, b2, spike_target_mask):
    """PKT_WR (address, data) list for one node. segments: [(layer, first_neuron_in_layer, count)]."""
    writes, weights, params, projections = [], [], [], []
    first_id = None
    for layer, first, count in segments:
        layer_first_id = HIDDEN_FIRST_ID if layer == 1 else OUTPUT_FIRST_ID
        if first_id is None:
            first_id = layer_first_id + first
        assert layer_first_id + first == first_id + len(params), "a node's neurons must have consecutive IDs"
        weight_matrix, bias, scale = (w1, b1, LAYER1_SCALE_Q8) if layer == 1 else (w2, b2, LAYER2_SCALE_Q8)
        source_first, source_count = (0, INPUTS) if layer == 1 else (HIDDEN_FIRST_ID, HIDDEN)
        projections.append((source_first, source_count, len(weights), len(params), count))
        # weights by source neuron: for every source, the weights to this segment's targets
        for source in range(source_count):
            weights.extend(int(weight_matrix[first + target, source]) for target in range(count))
        for target in range(count):
            params.append((int(bias[first + target]), scale, layer == 2))
    writes.append((core_address(REGION_REGISTERS, REG_NEURONS), (len(params) << 32) | first_id))
    writes.append((core_address(REGION_REGISTERS, REG_LIF), (BETA_Q15 << 32) | (THRESHOLD & 0xFFFFFFFF)))
    writes.append((core_address(REGION_REGISTERS, REG_DESTINATIONS), (0x00 << 8) | 0xFF))
    # hidden spikes go only to the boards that host the next layer (unicast copies, no broadcast)
    writes.append((core_address(REGION_REGISTERS, REG_SPIKE_TARGETS), spike_target_mask))
    for index, (source_first, source_count, base, target_first, target_count) in enumerate(projections):
        writes.append((core_address(REGION_REGISTERS, REG_PROJECTION + 2 * index), (source_count << 32) | source_first))
        writes.append((core_address(REGION_REGISTERS, REG_PROJECTION + 2 * index + 1),
                       (target_count << 48) | (target_first << 32) | base))
    for neuron, (bias, scale, is_output) in enumerate(params):
        writes.append((core_address(REGION_NEURONS, neuron), (int(is_output) << 32) | (scale << 16) | (bias & 0xFFFF)))
    weights += [0] * (-len(weights) % 4)
    for word in range(len(weights) // 4):
        data = 0
        for lane in range(4):
            data |= (weights[4 * word + lane] & 0xFFFF) << (16 * lane)
        writes.append((core_address(REGION_WEIGHTS, word), data))
    return writes, len(weights)


PARTITIONS = {
    "single": [[(1, 0, HIDDEN), (2, 0, OUTPUTS)]],
    "three": [[(1, 0, 64)], [(1, 64, 64)], [(2, 0, OUTPUTS)]],
}


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--samples", type=int, default=20, help="images written as simulation vectors")
    parser.add_argument("--accuracy-samples", type=int, default=1000, help="images used for the accuracy report")
    parser.add_argument("--timesteps", type=int, default=25)
    parser.add_argument("--partition", choices=sorted(PARTITIONS), default="single")
    parser.add_argument("--data-dir", type=Path, default=MNIST_RAW)
    parser.add_argument("--weights-dir", type=Path, default=HERE / "SNNWEIGHTS")
    parser.add_argument("--output-dir", type=Path, default=HERE / "SNNTB" / "mnist_vectors")
    args = parser.parse_args()

    images = read_idx_images(args.data_dir / "t10k-images-idx3-ubyte")
    labels = read_idx_labels(args.data_dir / "t10k-labels-idx1-ubyte")
    w1 = read_hex_signed(args.weights_dir / "layer1_weight.hex").reshape(HIDDEN, INPUTS)
    b1 = read_hex_signed(args.weights_dir / "layer1_bias.hex")
    w2 = read_hex_signed(args.weights_dir / "layer2_weight.hex").reshape(OUTPUTS, HIDDEN)
    b2 = read_hex_signed(args.weights_dir / "layer2_bias.hex")
    pixels = (images > 127).astype(np.int32)

    report = []
    accuracy_count = min(args.accuracy_samples, len(images))
    for name, pipelined, timesteps in (("same timestep (snn_mnist_top)", False, args.timesteps),
                                       ("pipelined (snn_neuron_core)", True, args.timesteps),
                                       ("pipelined, +1 timestep", True, args.timesteps + 1)):
        counts = simulate(pixels[:accuracy_count], w1, b1, w2, b2, timesteps, pipelined)
        accuracy = 100.0 * np.mean(counts.argmax(axis=1) == labels[:accuracy_count])
        report.append(f"accuracy {name}, {timesteps} timesteps, {accuracy_count} images: {accuracy:.2f}%")

    count = args.samples
    out = args.output_dir
    out.mkdir(parents=True, exist_ok=True)
    golden_pipelined = simulate(pixels[:count], w1, b1, w2, b2, args.timesteps, True)
    golden_same = simulate(pixels[:count], w1, b1, w2, b2, args.timesteps, False)
    (out / "golden_pipelined.hex").write_text("".join(f"{int(v):04x}\n" for v in golden_pipelined.flatten()))
    (out / "golden_same_timestep.hex").write_text("".join(f"{int(v):04x}\n" for v in golden_same.flatten()))
    (out / "labels.hex").write_text("".join(f"{int(v):x}\n" for v in labels[:count]))
    words = []
    for image in pixels[:count]:
        active = np.flatnonzero(image)
        words.append(len(active))
        words.extend(int(pixel) for pixel in active)
    (out / "input_spikes.hex").write_text("".join(f"{w:08x}\n" for w in words))

    for old in out.glob("core_load_node*.hex"):
        old.unlink()
    partition = PARTITIONS[args.partition]
    layer2_nodes = [node for node, segments in enumerate(partition) if any(layer == 2 for layer, _, _ in segments)]
    spike_target_mask = sum(1 << node for node in layer2_nodes)
    for node, segments in enumerate(partition):
        writes, weight_count = node_image(segments, w1, b1, w2, b2, spike_target_mask)
        lines = [f"{address:016x}{data:016x}\n" for address, data in writes] + ["f" * 32 + "\n"]
        (out / f"core_load_node{node}.hex").write_text("".join(lines))
        report.append(f"node {node}: {len(writes)} writes, {weight_count} weights, segments {segments}")

    report.append(f"vectors: {count} images, {args.timesteps} timesteps, partition {args.partition}, "
                  f"{len(words)} input words, golden pipelined predictions "
                  f"{golden_pipelined.argmax(axis=1).tolist()}, labels {labels[:count].tolist()}")
    (out / "vectors_info.txt").write_text("\n".join(report) + "\n")
    print("\n".join(report))


if __name__ == "__main__":
    main()
