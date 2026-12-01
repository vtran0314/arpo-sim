"""MobileNetV3 agent: train an image classifier to tell drones from birds.

Dataset layout (torchvision ImageFolder, one sub-folder per class):

    dataset/
        train/              <- optional; if train/ and val/ are missing,
            bird/*.jpg         the images are split automatically using --val-split
            drone/*.jpg
        val/
            bird/*.jpg
            drone/*.jpg

Examples:
    # Train (starts from ImageNet weights, saves best model to runs/mobilenet_v3/best.pth)
    python3 mobilenet_v3.py train -d /path/to/dataset -v

    # Accuracy, confusion matrix and speed on the validation images
    python3 mobilenet_v3.py benchmark -d /path/to/dataset -w runs/mobilenet_v3/best.pth

    # Is this a drone or a bird?
    python3 mobilenet_v3.py predict -w runs/mobilenet_v3/best.pth -i photo.jpg
"""

import argparse
import time
from pathlib import Path
from sys import exit

import matplotlib
matplotlib.use("Agg")  # save plots to files; works without a display
import matplotlib.pyplot as plt
import numpy
import torch
from torch import nn
from torch.utils.data import DataLoader, Subset
from torchvision import datasets, transforms
from torchvision.models import (
    MobileNet_V3_Large_Weights,
    MobileNet_V3_Small_Weights,
    mobilenet_v3_large,
    mobilenet_v3_small,
)

IMAGE_EXTENSIONS = {".jpg", ".jpeg", ".png", ".bmp", ".webp"}
IMAGENET_MEAN = [0.485, 0.456, 0.406]
IMAGENET_STD = [0.229, 0.224, 0.225]
ARCHS = {
    "small": (mobilenet_v3_small, MobileNet_V3_Small_Weights.IMAGENET1K_V1),
    "large": (mobilenet_v3_large, MobileNet_V3_Large_Weights.IMAGENET1K_V2),
}


class MobileNetV3_Agent:
    def __init__(self, args):
        self.name = args.name
        self.verbose = args.verbose
        self.weight = args.weights
        self.arch = args.arch
        self.image_size = args.image_size
        self.device = torch.device("cuda" if torch.cuda.is_available() else "cpu")
        self.classes = None
        self.model = None
        self.history = {"train_loss": [], "train_acc": [], "val_loss": [], "val_acc": []}

        # A saved checkpoint knows its own architecture and class names.
        if self.weight and Path(self.weight).is_file():
            self._load_checkpoint(self.weight)

        if self.verbose:
            print("Agent created")
            print(f"  name:    {self.name}")
            print(f"  arch:    mobilenet_v3_{self.arch}")
            print(f"  weights: {self.weight}")
            print(f"  device:  {self.device}")
            if self.classes:
                print(f"  classes: {self.classes}")

    # ------------------------------------------------------------------ model

    def _build_model(self, num_classes, pretrained):
        """MobileNetV3 with its last layer replaced to output `num_classes` scores."""
        builder, imagenet_weights = ARCHS[self.arch]
        model = builder(weights=imagenet_weights if pretrained else None)
        last = model.classifier[-1]
        model.classifier[-1] = nn.Linear(last.in_features, num_classes)
        return model.to(self.device)

    def _load_checkpoint(self, path):
        ckpt = torch.load(path, map_location=self.device)
        self.arch = ckpt["arch"]
        self.classes = ckpt["classes"]
        self.image_size = ckpt.get("image_size", self.image_size)
        self.model = self._build_model(len(self.classes), pretrained=False)
        self.model.load_state_dict(ckpt["model_state"])

    def _save_checkpoint(self, path):
        path.parent.mkdir(parents=True, exist_ok=True)
        torch.save(
            {
                "model_state": self.model.state_dict(),
                "arch": self.arch,
                "classes": self.classes,
                "image_size": self.image_size,
                "name": self.name,
            },
            path,
        )

    # ------------------------------------------------------------------- data

    def _transforms(self, train):
        if train:
            # Augmentation: drones and birds appear at many sizes, angles and lighting.
            return transforms.Compose([
                transforms.RandomResizedCrop(self.image_size, scale=(0.6, 1.0)),
                transforms.RandomHorizontalFlip(),
                transforms.RandomRotation(15),
                transforms.ColorJitter(brightness=0.3, contrast=0.3, saturation=0.3),
                transforms.ToTensor(),
                transforms.Normalize(IMAGENET_MEAN, IMAGENET_STD),
            ])
        return transforms.Compose([
            transforms.Resize(int(self.image_size * 1.14)),
            transforms.CenterCrop(self.image_size),
            transforms.ToTensor(),
            transforms.Normalize(IMAGENET_MEAN, IMAGENET_STD),
        ])

    def _load_data(self, data_set, val_split, batch_size, workers, seed):
        """Return (train_loader, val_loader) from an ImageFolder dataset."""
        data_set = Path(data_set)
        if (data_set / "train").is_dir() and (data_set / "val").is_dir():
            train_ds = datasets.ImageFolder(data_set / "train", self._transforms(train=True))
            val_ds = datasets.ImageFolder(data_set / "val", self._transforms(train=False))
            classes = train_ds.classes
        else:
            # One folder of class sub-folders: split it into train and val.
            # Two ImageFolders over the same files so train and val get different transforms.
            train_full = datasets.ImageFolder(data_set, self._transforms(train=True))
            val_full = datasets.ImageFolder(data_set, self._transforms(train=False))
            classes = train_full.classes
            n_val = max(1, int(len(train_full) * val_split))
            order = torch.randperm(len(train_full), generator=torch.Generator().manual_seed(seed))
            train_ds = Subset(train_full, order[n_val:].tolist())
            val_ds = Subset(val_full, order[:n_val].tolist())

        if self.classes is not None and self.classes != classes:
            print(f"Dataset classes {classes} don't match the checkpoint's {self.classes}")
            exit(1)
        self.classes = classes

        pin = self.device.type == "cuda"
        train_loader = DataLoader(train_ds, batch_size=batch_size, shuffle=True,
                                  num_workers=workers, pin_memory=pin)
        val_loader = DataLoader(val_ds, batch_size=batch_size, shuffle=False,
                                num_workers=workers, pin_memory=pin)
        if self.verbose:
            print(f"Classes: {self.classes}")
            print(f"Train images: {len(train_ds)}  Val images: {len(val_ds)}")
        return train_loader, val_loader

    # ------------------------------------------------------------------ train

    def train(self, data_set, epochs=10, batch_size=32, lr=1e-3, val_split=0.2,
              workers=2, seed=42, output=Path("runs/mobilenet_v3")):
        if self.verbose:
            print("Training agent")
        torch.manual_seed(seed)
        train_loader, val_loader = self._load_data(data_set, val_split, batch_size, workers, seed)

        if self.model is None:
            # Start from ImageNet weights unless told not to: far better with small datasets.
            self.model = self._build_model(len(self.classes), pretrained=self.weight != "none")

        criterion = nn.CrossEntropyLoss()
        optimizer = torch.optim.AdamW(self.model.parameters(), lr=lr, weight_decay=1e-4)
        scheduler = torch.optim.lr_scheduler.CosineAnnealingLR(optimizer, T_max=epochs)

        best_acc = -1.0
        output = Path(output)
        for epoch in range(1, epochs + 1):
            start = time.time()
            self.model.train()
            total_loss, correct, seen = 0.0, 0, 0
            for images, labels in train_loader:
                images, labels = images.to(self.device), labels.to(self.device)
                optimizer.zero_grad()
                logits = self.model(images)
                loss = criterion(logits, labels)
                loss.backward()
                optimizer.step()
                total_loss += loss.item() * labels.size(0)
                correct += (logits.argmax(1) == labels).sum().item()
                seen += labels.size(0)
            scheduler.step()

            val_loss, val_acc, _, _ = self._evaluate(val_loader, criterion)
            self.history["train_loss"].append(total_loss / seen)
            self.history["train_acc"].append(correct / seen)
            self.history["val_loss"].append(val_loss)
            self.history["val_acc"].append(val_acc)

            print(f"Epoch {epoch}/{epochs}  "
                  f"train loss {total_loss / seen:.4f} acc {correct / seen:.3f}  |  "
                  f"val loss {val_loss:.4f} acc {val_acc:.3f}  ({time.time() - start:.1f}s)")

            if val_acc > best_acc:
                best_acc = val_acc
                self._save_checkpoint(output / "best.pth")
                if self.verbose:
                    print(f"  saved new best model ({val_acc:.3f}) to {output / 'best.pth'}")

        self._save_checkpoint(output / "last.pth")
        self._plot_history(output / "training_curves.png")

        # Report on the best model, not the last epoch.
        self._load_checkpoint(output / "best.pth")
        print(f"\nBest val accuracy: {best_acc:.3f}  (model: {output / 'best.pth'})")
        self._stats(val_loader)

    @torch.no_grad()
    def _evaluate(self, loader, criterion=None):
        """Return (loss, accuracy, true labels, predicted labels)."""
        self.model.eval()
        criterion = criterion or nn.CrossEntropyLoss()
        total_loss, y_true, y_pred = 0.0, [], []
        for images, labels in loader:
            images, labels = images.to(self.device), labels.to(self.device)
            logits = self.model(images)
            total_loss += criterion(logits, labels).item() * labels.size(0)
            y_true.extend(labels.tolist())
            y_pred.extend(logits.argmax(1).tolist())
        y_true, y_pred = numpy.array(y_true), numpy.array(y_pred)
        return total_loss / len(y_true), float((y_true == y_pred).mean()), y_true, y_pred

    # -------------------------------------------------------------- benchmark

    def benchmark(self, data_set, batch_size=32, val_split=0.2, workers=2, seed=42):
        """How well (accuracy per class) and how fast (images/sec) the model is."""
        if self.verbose:
            print("Computing benchmark")
        if self.model is None:
            print("benchmark needs a trained model: pass --weights path/to/best.pth")
            exit(1)
        _, val_loader = self._load_data(data_set, val_split, batch_size, workers, seed)
        self._stats(val_loader)

        # Speed: single-image latency, the case that matters for a live camera feed.
        self.model.eval()
        image = torch.randn(1, 3, self.image_size, self.image_size, device=self.device)
        with torch.no_grad():
            for _ in range(10):  # warm-up
                self.model(image)
            if self.device.type == "cuda":
                torch.cuda.synchronize()
            runs = 100
            start = time.perf_counter()
            for _ in range(runs):
                self.model(image)
            if self.device.type == "cuda":
                torch.cuda.synchronize()
        latency_ms = (time.perf_counter() - start) / runs * 1000
        params = sum(p.numel() for p in self.model.parameters())
        print(f"\nSpeed on {self.device}: {latency_ms:.2f} ms/image  ({1000 / latency_ms:.1f} FPS)")
        print(f"Parameters: {params / 1e6:.2f} M")

    def _stats(self, loader):
        """Print accuracy, per-class precision/recall and the confusion matrix."""
        if self.verbose:
            print("Printing stats")
        _, acc, y_true, y_pred = self._evaluate(loader)
        n = len(self.classes)
        confusion = numpy.zeros((n, n), dtype=int)
        for t, p in zip(y_true, y_pred):
            confusion[t, p] += 1

        print(f"\nAccuracy: {acc:.3f} on {len(y_true)} images")
        print(f"{'class':<12}{'precision':>10}{'recall':>10}{'images':>10}")
        for i, name in enumerate(self.classes):
            predicted = confusion[:, i].sum()
            actual = confusion[i, :].sum()
            precision = confusion[i, i] / predicted if predicted else 0.0
            recall = confusion[i, i] / actual if actual else 0.0
            print(f"{name:<12}{precision:>10.3f}{recall:>10.3f}{actual:>10}")

        print("\nConfusion matrix (rows = actual, columns = predicted):")
        print(" " * 12 + "".join(f"{c:>10}" for c in self.classes))
        for i, name in enumerate(self.classes):
            print(f"{name:<12}" + "".join(f"{v:>10}" for v in confusion[i]))

    # ---------------------------------------------------------------- predict

    @torch.no_grad()
    def predict(self, image_path):
        """Print the predicted class and confidence for an image or a folder of images."""
        from PIL import Image

        if self.model is None:
            print("predict needs a trained model: pass --weights path/to/best.pth")
            exit(1)
        image_path = Path(image_path)
        paths = sorted(p for p in image_path.rglob("*") if p.suffix.lower() in IMAGE_EXTENSIONS) \
            if image_path.is_dir() else [image_path]

        self.model.eval()
        tf = self._transforms(train=False)
        for path in paths:
            image = tf(Image.open(path).convert("RGB")).unsqueeze(0).to(self.device)
            probs = torch.softmax(self.model(image), dim=1)[0]
            conf, idx = probs.max(0)
            scores = "  ".join(f"{c}={p:.2f}" for c, p in zip(self.classes, probs.tolist()))
            print(f"{path}: {self.classes[idx]} ({conf:.1%})   [{scores}]")

    def _plot_history(self, path):
        epochs = range(1, len(self.history["train_loss"]) + 1)
        fig, (ax_loss, ax_acc) = plt.subplots(1, 2, figsize=(10, 4))
        ax_loss.plot(epochs, self.history["train_loss"], label="train")
        ax_loss.plot(epochs, self.history["val_loss"], label="val")
        ax_loss.set(title="Loss", xlabel="epoch")
        ax_acc.plot(epochs, self.history["train_acc"], label="train")
        ax_acc.plot(epochs, self.history["val_acc"], label="val")
        ax_acc.set(title="Accuracy", xlabel="epoch", ylim=(0, 1))
        for ax in (ax_loss, ax_acc):
            ax.legend()
            ax.grid(alpha=0.3)
        fig.tight_layout()
        fig.savefig(path, dpi=120)
        plt.close(fig)
        if self.verbose:
            print(f"Saved training curves to {path}")


if __name__ == "__main__":
    parser = argparse.ArgumentParser(
        prog="MobileNetV3",
        description="Simple implementation of MobileNetV3. Meant to benchmark specs of agent "
                    "for multi-modal scenario (drone vs bird classification).")
    parser.add_argument("mode", choices=["train", "benchmark", "predict"],
                        help="train a model, benchmark a trained one, or predict images")
    parser.add_argument("-n", "--name", type=str, default="mobilenet_v3", help="Name of agent (Default: mobilenet_v3)")
    parser.add_argument("-w", "--weights", default="imagenet",
                        help="'imagenet' (default, pretrained start), 'none' (random start), "
                             "or a .pth checkpoint saved by this script")
    parser.add_argument("-a", "--arch", choices=list(ARCHS), default="small",
                        help="MobileNetV3 size: small(default) (faster, good for Jetson) or large")
    parser.add_argument("-v", "--verbose", action="store_true", help="Debugging flag for logging")
    parser.add_argument("-d", "--dataset", type=Path, help="Path to dataset (train / benchmark)")
    parser.add_argument("-i", "--image", type=Path, help="Image or folder of images (predict)")
    parser.add_argument("-e", "--epochs", type=int, default=10)
    parser.add_argument("-b", "--batch-size", type=int, default=32)
    parser.add_argument("--lr", type=float, default=1e-3, help="Learning rate (default:1e-3)")
    parser.add_argument("--val-split", type=float, default=0.2,
                        help="Fraction held out for validation when the dataset has no train/val folders (default: 0.2)")
    parser.add_argument("--image-size", type=int, default=224, help="Size of image resolution in px (default:224)")
    parser.add_argument("--workers", type=int, default=2, help="Data loading processes (default:2)")
    parser.add_argument("--seed", type=int, default=42, help="Seed of training (default:42)")
    parser.add_argument("-o", "--output", type=Path, default=Path("runs/mobilenet_v3"),
                        help="Where checkpoints and plots are saved (default:runs/mobilenet_v3)")
    args = parser.parse_args()

    # Checks the inputs each mode needs exist
    if args.mode in ("train", "benchmark"):
        if args.dataset is None or not args.dataset.exists():
            print(f"Dataset path does not exist: {args.dataset}")
            exit(1)
    if args.mode == "predict" and (args.image is None or not args.image.exists()):
        print(f"Image path does not exist: {args.image}")
        exit(1)
    if args.weights not in ("imagenet", "none") and not Path(args.weights).is_file():
        print(f"Weights file does not exist: {args.weights}")
        exit(1)

    mobilenet = MobileNetV3_Agent(args)

    if args.mode == "train":
        mobilenet.train(args.dataset, epochs=args.epochs, batch_size=args.batch_size, lr=args.lr,
                        val_split=args.val_split, workers=args.workers, seed=args.seed,
                        output=args.output)
    elif args.mode == "benchmark":
        mobilenet.benchmark(args.dataset, batch_size=args.batch_size, val_split=args.val_split,
                            workers=args.workers, seed=args.seed)
    else:
        mobilenet.predict(args.image)
