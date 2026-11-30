"""Validate exported Q8 weights against full MNIST IDX test images."""

import argparse
import struct
from pathlib import Path

import numpy as np

from data_location import DATA_DIR, MNIST_RAW  # noqa: F401


BETA_Q15 = 31130
THRESHOLD = 256


def read_idx_images(path: Path) -> np.ndarray:
    with path.open("rb") as handle:
        magic, count, rows, columns = struct.unpack(">IIII", handle.read(16))
        if magic != 2051:
            raise ValueError(f"invalid MNIST image file magic: {magic}")
        images = np.frombuffer(handle.read(), dtype=np.uint8)
    return images.reshape(count, rows * columns)


def read_idx_labels(path: Path) -> np.ndarray:
    with path.open("rb") as handle:
        magic, count = struct.unpack(">II", handle.read(8))
        if magic != 2049:
            raise ValueError(f"invalid MNIST label file magic: {magic}")
        labels = np.frombuffer(handle.read(), dtype=np.uint8)
    return labels.reshape(count)


def read_hex_signed(path: Path) -> np.ndarray:
    values = []
    for line in path.read_text(encoding="ascii").splitlines():
        text = line.strip()
        if text:
            raw = int(text, 16)
            values.append(raw - 0x10000 if raw & 0x8000 else raw)
    return np.asarray(values, dtype=np.int32)


def dense_lif(
    batch_spikes: np.ndarray,
    weights: np.ndarray,
    bias: np.ndarray,
    membrane: np.ndarray,
    input_scale: int = 256,
) -> tuple[np.ndarray, np.ndarray]:
    accumulator = batch_spikes.astype(np.int32) @ weights.T.astype(np.int32)
    if input_scale != 256:
        accumulator = (accumulator.astype(np.int64) * input_scale >> 8).astype(np.int32)
    accumulator += bias

    decayed = (membrane.astype(np.int64) * BETA_Q15 >> 15).astype(np.int32)
    candidate = decayed + accumulator
    spikes = (candidate >= THRESHOLD).astype(np.int16)
    updated = np.where(spikes.astype(bool), candidate - THRESHOLD, candidate)
    return spikes, updated.astype(np.int32)


def validate(
    image_path: Path,
    label_path: Path,
    layer1_weights: Path,
    layer1_biases: Path,
    layer2_weights: Path,
    layer2_biases: Path,
    samples: int,
    timesteps: int,
) -> float:
    images = read_idx_images(image_path)
    labels = read_idx_labels(label_path)
    count = min(samples, len(images), len(labels))

    w1 = read_hex_signed(layer1_weights).reshape(128, 784)
    b1 = read_hex_signed(layer1_biases).reshape(128)
    w2 = read_hex_signed(layer2_weights).reshape(10, 128)
    b2 = read_hex_signed(layer2_biases).reshape(10)

    input_spikes = (images[:count] > 127).astype(np.int16)
    mem1 = np.zeros((count, 128), dtype=np.int32)
    mem2 = np.zeros((count, 10), dtype=np.int32)
    class_counts = np.zeros((count, 10), dtype=np.int32)
    layer1_current = (w1.astype(np.int32) @ input_spikes.T.astype(np.int32)).T
    layer1_current = (layer1_current.astype(np.int64) * 13 >> 8).astype(np.int32) + b1

    for timestep in range(timesteps):
        decayed1 = (mem1.astype(np.int64) * BETA_Q15 >> 15).astype(np.int32)
        candidate1 = decayed1 + layer1_current
        spikes1 = (candidate1 >= THRESHOLD).astype(np.int16)
        mem1 = np.where(spikes1.astype(bool), candidate1 - THRESHOLD, candidate1).astype(np.int32)

        spikes2, mem2 = dense_lif(spikes1, w2, b2, mem2)
        class_counts += spikes2

    predictions = class_counts.argmax(axis=1)
    correct = int(np.sum(predictions == labels[:count]))
    accuracy = 100.0 * correct / count
    print(f"RTL fixed-point MNIST accuracy ({count} samples, {timesteps} timesteps): {accuracy:.2f}%")
    print(f"Correct predictions: {correct}/{count}")
    return accuracy


if __name__ == "__main__":
    parser = argparse.ArgumentParser()
    parser.add_argument("--images",
                        default=MNIST_RAW / "t10k-images-idx3-ubyte")
    parser.add_argument("--labels",
                        default=MNIST_RAW / "t10k-labels-idx1-ubyte")
    parser.add_argument("--layer1-weights", default=Path(__file__).resolve().parent.parent / "SNNWEIGHTS" / "layer1_weight.hex")
    parser.add_argument("--layer1-biases", default=Path(__file__).resolve().parent.parent / "SNNWEIGHTS" / "layer1_bias.hex")
    parser.add_argument("--layer2-weights", default=Path(__file__).resolve().parent.parent / "SNNWEIGHTS" / "layer2_weight.hex")
    parser.add_argument("--layer2-biases", default=Path(__file__).resolve().parent.parent / "SNNWEIGHTS" / "layer2_bias.hex")
    parser.add_argument("--samples", type=int, default=1000)
    parser.add_argument("--timesteps", type=int, default=25)
    args = parser.parse_args()
    validate(
        args.images, args.labels,
        args.layer1_weights, args.layer1_biases,
        args.layer2_weights, args.layer2_biases,
        args.samples, args.timesteps,
    )
