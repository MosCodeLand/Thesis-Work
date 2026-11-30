"""Export trained PyTorch weights as signed fixed-point hexadecimal FPGA memories."""

import argparse
from pathlib import Path

import torch


def quantize(value: torch.Tensor, fraction_bits: int) -> torch.Tensor:
    """Shift a float tensor left by 2^fraction_bits, round it, and saturate to signed 16 bits."""
    scale = 1 << fraction_bits
    # Round-to-nearest values then clamp both positive and negative signed-16-bit limits.
    return torch.clamp(torch.round(value * scale), -(1 << 15), (1 << 15) - 1).to(torch.int16)


def signed_hex(value: int) -> str:
    """Convert a signed integer to an unsigned four-digit hexadecimal text value."""
    # Mask off the low 16 bits so the same representation is valid for positive and negative values.
    return f"{value & 0xffff:04x}"


def export_weights(model_path: Path, output_dir: Path, fraction_bits: int):
    """Read a checkpoint and write per-layer weight, bias, and format metadata files."""
    state = torch.load(model_path, map_location="cpu", weights_only=True)
    output_dir.mkdir(parents=True, exist_ok=True)
    layer_sizes = []

    for layer_index, name in enumerate(("fc1", "fc2"), start=1):
        weight_name = f"{name}.weight"
        bias_name = f"{name}.bias"
        if weight_name not in state:
            raise KeyError(f"Missing {weight_name} in checkpoint")

        weight = quantize(state[weight_name], fraction_bits)
        bias = quantize(state[bias_name], fraction_bits)
        weight_path = output_dir / f"layer{layer_index}_weight.hex"
        bias_path = output_dir / f"layer{layer_index}_bias.hex"

        with weight_path.open("w", encoding="ascii") as weight_file:
            for neuron_row in weight:
                for value in neuron_row.tolist():
                    # Write one 16-bit signed value per output-neuron-major weight entry.
                    weight_file.write(signed_hex(value) + "\n")
        bias_path.write_text(
            "".join(signed_hex(value) + "\n" for value in bias.tolist()),
            encoding="ascii",
        )
        layer_sizes.append(weight.shape)

    (output_dir / "fixed_point_config.txt").write_text(
        f"WIDTH=16\nFRACTION_BITS={fraction_bits}\n"
        f"LAYER_SHAPE={','.join(f'{rows}x{cols}' for rows, cols in layer_sizes)}\n",
        encoding="ascii",
    )
    print(f"Exported fixed-point weights to {output_dir}")


if __name__ == "__main__":
    parser = argparse.ArgumentParser()
    parser.add_argument("--model", type=Path, default=Path(__file__).resolve().parent.parent / "mnist_lif_snn.pt",
                        help="Path to the trained PyTorch state dictionary")
    parser.add_argument("--output-dir", type=Path, default=Path(__file__).resolve().parent.parent / "SNNWEIGHTS",
                        help="Directory receiving hexadecimal weights, biases, and metadata")
    parser.add_argument("--fraction-bits", type=int, default=8,
                        help="Number of fractional bits used by Q-format weight quantization")
    args = parser.parse_args()
    export_weights(args.model, args.output_dir, args.fraction_bits)
