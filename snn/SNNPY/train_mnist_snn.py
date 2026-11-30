"""Train and save a fully connected MNIST leaky-integrate-and-fire network."""

import argparse
from pathlib import Path

import snntorch as snn
import torch
import torch.nn as nn
from snntorch import surrogate
from torch.utils.data import DataLoader
from torchvision import datasets, transforms

from data_location import DATA_DIR, MNIST_RAW  # noqa: F401


class MNIST_LIF_SNN(nn.Module):
    """Two-layer fully connected LIF network for 28x28 MNIST images.

    Args:
        beta: Membrane decay factor, where each timestep retains beta and discards 1-beta.
        hidden: Number of neurons in the single hidden dense layer.
        time_steps: Number of discrete LIF simulation cycles for each image.
    """

    def __init__(self, beta: float = 0.95, hidden: int = 128, time_steps: int = 25):
        super().__init__()
        self.time_steps = time_steps
        spike_grad = surrogate.fast_sigmoid(slope=25)
        self.fc1 = nn.Linear(784, hidden)
        self.lif1 = snn.Leaky(beta=beta, spike_grad=spike_grad)
        self.fc2 = nn.Linear(hidden, 10)
        self.lif2 = snn.Leaky(beta=beta, spike_grad=spike_grad)

    def forward(self, x):
        """Run an image batch through 25 or configured LIF timesteps.

        Args:
            x: Tensor shaped [batch_size, 1, 28, 28] containing MNIST pixels.

        Returns:
            Tensor shaped [batch_size, 10] containing cumulative output-class spikes.
        """
        batch_size = x.shape[0]
        mem1 = self.lif1.init_leaky()
        mem2 = self.lif2.init_leaky()
        spk2_rec = []
        x_flat = x.view(batch_size, -1)

        for _ in range(self.time_steps):
            # Scale each floating image pixel by 0.05 before forming the first-layer current.
            cur1 = self.fc1(x_flat * 0.05)
            spk1, mem1 = self.lif1(cur1, mem1)
            cur2 = self.fc2(spk1)
            spk2, mem2 = self.lif2(cur2, mem2)
            spk2_rec.append(spk2)

        # Stack 10-class spike vectors over time, then sum to produce one class score per output.
        return torch.stack(spk2_rec, dim=0).sum(dim=0)


def load_data(batch_size: int, data_dir: Path):
    """Download MNIST when needed and return training and test DataLoaders.

    Args:
        batch_size: Images processed together by each training or evaluation iteration.
        data_dir: Root directory for downloaded MNIST files.

    Returns:
        Tuple containing shuffled training and ordered test DataLoaders.
    """
    transform = transforms.Compose([
        transforms.ToTensor(),
        transforms.Lambda(lambda value: value.reshape(-1)),
    ])
    train_set = datasets.MNIST(root=data_dir, train=True, download=True, transform=transform)
    test_set = datasets.MNIST(root=data_dir, train=False, download=True, transform=transform)
    train_loader = DataLoader(train_set, batch_size=batch_size, shuffle=True)
    test_loader = DataLoader(test_set, batch_size=batch_size)
    return train_loader, test_loader


@torch.no_grad()
def accuracy(model, loader, device):
    """Evaluate top-spike-count accuracy without gradient tracking.

    Args:
        model: Trained MNIST LIF network.
        loader: Test DataLoader.
        device: CPU or CUDA target.

    Returns:
        Percentage of correctly classified examples.
    """
    model.eval()
    correct = 0
    total = 0
    for data, target in loader:
        data, target = data.to(device), target.to(device)
        predicted = model(data).argmax(dim=1)
        correct += (predicted == target).sum().item()
        total += target.numel()
    return 100.0 * correct / total


def train(args):
    """Train the network, print per-epoch metrics, and save the state dictionary."""
    device = torch.device("cuda" if torch.cuda.is_available() else "cpu")
    data_dir = Path(args.data_dir)
    train_loader, test_loader = load_data(args.batch_size, data_dir)
    model = MNIST_LIF_SNN(beta=args.beta, hidden=args.hidden, time_steps=args.time_steps).to(device)

    optimizer = torch.optim.Adam(model.parameters(), lr=args.learning_rate)
    loss_fn = nn.CrossEntropyLoss()

    model.train()
    for epoch in range(1, args.epochs + 1):
        running_loss = 0.0
        for data, target in train_loader:
            data, target = data.to(device), target.to(device)
            optimizer.zero_grad()
            logits = model(data)
            loss = loss_fn(logits, target)
            loss.backward()
            optimizer.step()
            running_loss += loss.item() * target.size(0)

        test_accuracy = accuracy(model, test_loader, device)
        print(f"Epoch {epoch}/{args.epochs} loss={running_loss / len(train_loader.dataset):.4f} "
              f"test_accuracy={test_accuracy:.2f}%")

    output_dir = Path(args.output_dir)
    output_dir.mkdir(parents=True, exist_ok=True)
    torch.save(model.state_dict(), output_dir / "mnist_lif_snn.pt")
    print(f"Saved model to {output_dir / 'mnist_lif_snn.pt'}")
    return model, test_loader, device


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description="Train a fully connected MNIST LIF SNN")
    parser.add_argument("--epochs", type=int, default=5,
                        help="Number of complete passes through the training dataset")
    parser.add_argument("--batch-size", type=int, default=128,
                        help="Number of MNIST images per optimizer iteration")
    parser.add_argument("--time-steps", type=int, default=25,
                        help="Number of LIF membrane-update cycles per image")
    parser.add_argument("--hidden", type=int, default=128,
                        help="Number of neurons in the single hidden dense layer")
    parser.add_argument("--beta", type=float, default=0.95,
                        help="Membrane retention factor applied every timestep")
    parser.add_argument("--learning-rate", type=float, default=1e-3,
                        help="Adam optimizer learning rate")
    parser.add_argument("--data-dir", type=Path, default=DATA_DIR,
                        help="Root directory containing or receiving MNIST files")
    parser.add_argument("--output-dir", type=Path, default=Path(__file__).resolve().parent.parent,
                        help="Directory receiving the trained state dictionary")
    args = parser.parse_args()
    train(args)
