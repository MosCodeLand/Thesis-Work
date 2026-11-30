"""Compare floating-point and fixed-point integer inference on MNIST samples."""

import argparse
from pathlib import Path

import torch
from torchvision import datasets, transforms

from train_mnist_snn import MNIST_LIF_SNN

from data_location import DATA_DIR, MNIST_RAW  # noqa: F401


WEIGHT_SCALE = 1 << 8


def quantize_symmetric(value, scale=WEIGHT_SCALE):
    """Scale a float tensor by Q8, round it, and saturate it for signed 32-bit accumulators."""
    # Multiply by 256 (shift left 8 bits), round, then clamp the signed-16 range.
    return torch.clamp(torch.round(value * scale), -32768, 32767).to(torch.int32)


def lif_dense_fixed(input_spikes: torch.Tensor, weight: torch.Tensor, bias: torch.Tensor,
                    membrane: torch.Tensor, input_scale: int = 256,
                    beta_int: int = 31130, threshold: int = 256) -> tuple[torch.Tensor, torch.Tensor]:
    """Evaluate one fixed-point dense LIF layer for all batch entries.

    Args:
        input_spikes: Integer spike matrix with one row per batch item.
        weight: Signed Q8 output-neuron-major weight matrix.
        bias: Signed Q8 bias vector.
        membrane: Signed membrane state before the timestep.
        input_scale: Optional first-layer pixel scale; 256 means no extra normalization.
        beta_int: Signed Q15 membrane decay coefficient.
        threshold: Signed membrane threshold.

    Returns:
        A tuple containing one output-spike matrix and one updated-membrane matrix.
    """
    accumulator = torch.zeros((input_spikes.shape[0], weight.shape[0]), dtype=torch.int32)
    for neuron in range(weight.shape[0]):
        # Matrix multiplication validates each input spike against every weight in this neuron row.
        accumulator[:, neuron] = (input_spikes.to(torch.int32) @ weight[neuron].to(torch.int32))
        if input_scale != 256:
            accumulator[:, neuron] = (
                accumulator[:, neuron] * input_scale
            ) >> 8
    # Add the quantized bias to each neuron accumulator.
    accumulator = accumulator + bias
    # Multiply by Q15 beta, then arithmetic-right-shift by 15 positions to implement decay.
    membrane = ((membrane.to(torch.int32) * beta_int) >> 15) + accumulator
    # Generate a spike whenever membrane is greater than or equal to threshold.
    spikes = (membrane >= threshold).to(torch.int16)
    # Subtract threshold from every spiking neuron; leave non-spiking membrane values unchanged.
    membrane = torch.where(spikes.bool(), membrane - threshold, membrane)
    return spikes, membrane


@torch.no_grad()
def validate(args):
    """Load the trained model, evaluate float and fixed-point inference, and print accuracy."""
    checkpoint = torch.load(args.model, map_location="cpu", weights_only=True)
    model = MNIST_LIF_SNN(beta=0.95, hidden=args.hidden, time_steps=args.time_steps)
    model.load_state_dict(checkpoint)
    model.eval()

    transform = transforms.Compose([transforms.ToTensor(), transforms.Lambda(lambda x: x.reshape(-1))])
    test_set = datasets.MNIST(root=args.data_dir, train=False, download=True, transform=transform)
    sample_count = min(args.samples, len(test_set))

    layers = []
    for name in ("fc1", "fc2"):
        weight = quantize_symmetric(checkpoint[f"{name}.weight"])
        bias = quantize_symmetric(checkpoint[f"{name}.bias"])
        layers.append((weight, bias))

    correct_float = 0
    correct_fixed = 0
    for index in range(sample_count):
        image, label = test_set[index]
        image_batch = image.unsqueeze(0)
        float_prediction = model(image_batch).argmax(dim=1).item()
        correct_float += float_prediction == label

        fixed_output_spikes = torch.zeros((args.time_steps, 10), dtype=torch.int32)
        mem1 = torch.zeros(1, args.hidden, dtype=torch.int32)
        mem2 = torch.zeros(1, 10, dtype=torch.int32)
        input_bits = torch.where(image > 0.5, torch.ones(784, dtype=torch.int16),
                                 torch.zeros(784, dtype=torch.int16)).unsqueeze(0)

        for step in range(args.time_steps):
            # The first layer receives constant-valued MNIST pixels scaled by 0.05.
            # Binary pixels are represented as 13 in this Q8-scaled MAC stage.
            spk1, mem1 = lif_dense_fixed(
                input_bits, layers[0][0], layers[0][1], mem1, input_scale=13)
            spk2, mem2 = lif_dense_fixed(spk1, layers[1][0], layers[1][1], mem2)
            fixed_output_spikes[step] = spk2

        fixed_prediction = fixed_output_spikes.sum(dim=0).argmax().item()
        correct_fixed += fixed_prediction == label

        if index < args.details:
            print(f"Sample {index}: float={float_prediction}, fixed={fixed_prediction}, label={label}")

    print(f"Float accuracy: {100.0 * correct_float / sample_count:.2f}%")
    print(f"Fixed-point accuracy: {100.0 * correct_fixed / sample_count:.2f}%")


if __name__ == "__main__":
    parser = argparse.ArgumentParser()
    parser.add_argument("--model", type=Path, default=Path(__file__).resolve().parent.parent / "mnist_lif_snn.pt",
                        help="Path to the trained PyTorch state dictionary")
    parser.add_argument("--data-dir", type=Path, default=DATA_DIR,
                        help="Root directory containing or receiving MNIST data")
    parser.add_argument("--samples", type=int, default=1000,
                        help="Maximum number of test images to validate")
    parser.add_argument("--details", type=int, default=10,
                        help="Number of individual predictions printed for comparison")
    parser.add_argument("--time-steps", type=int, default=25,
                        help="Number of LIF simulation timesteps")
    parser.add_argument("--hidden", type=int, default=128,
                        help="Number of neurons in the single hidden dense layer")
    args = parser.parse_args()
    validate(args)
