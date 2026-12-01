"""Build an image-classification dataset from the UAVSwarm tracking dataset.

UAVSwarm (drone-swarm videos, drones only) is a tracking dataset: tiny drones
(median ~21x17 px) labelled inside full video frames. This script turns it into
the ImageFolder layout that mobilenet_v3.py trains on:

    <output>/
        train/  background/  drone/  [bird/]
        val/    background/  drone/  [bird/]

    drone       a crop around each labelled drone, with some surrounding context
    background  drone-free crops of the same sizes from the same frames
    bird        optional: copied from --bird-dir

UAVSwarm's train/ sequences become train/ and its test/ sequences become val/,
so no video appears in both (neighbouring frames are near-duplicates).

Example (inside the agents container):
    python3 prepare_uavswarm.py --uavswarm ~/data/UAVSwarm-dataset-master \\
        -o ~/ws/data/uavswarm_cls [--bird-dir ~/ws/data/birds] -v
    python3 mobilenet_v3.py train -d ~/ws/data/uavswarm_cls -v
"""

import argparse
import configparser
import random
import shutil
from collections import defaultdict
from pathlib import Path
from sys import exit

from PIL import Image

IMAGE_EXTENSIONS = {".jpg", ".jpeg", ".png", ".bmp", ".webp"}


def _square_box(cx, cy, side, img_w, img_h):
    """Square (left, top, right, bottom) of `side` pixels centred on (cx, cy), kept inside the image."""
    side = min(side, img_w, img_h)
    left = min(max(0, int(cx - side / 2)), img_w - side)
    top = min(max(0, int(cy - side / 2)), img_h - side)
    return left, top, left + side, top + side


def _overlaps(box, others):
    left, top, right, bottom = box
    return any(left < r and l < right and top < b and t < bottom for l, t, r, b in others)


def _read_gt(seq):
    """Return {frame: [(x, y, w, h), ...]} from a sequence's gt/gt.txt."""
    # gt.txt rows: frame, track id, x, y, w, h, active, class, visibility
    boxes = defaultdict(list)
    for line in (seq / "gt" / "gt.txt").read_text().splitlines():
        values = line.split(",")
        if len(values) < 6 or (len(values) > 6 and float(values[6]) == 0):
            continue  # ignored object
        frame, x, y, w, h = int(values[0]), *map(float, values[2:6])
        if w > 0 and h > 0:
            boxes[frame].append((x, y, w, h))
    return boxes


def prepare_uavswarm(src, out, bird_dir=None, frame_step=10, crop_scale=2.0, min_crop=32,
                     bg_ratio=1.0, seed=42, verbose=False):
    src, out = Path(src), Path(out)
    if out.exists() and any(out.iterdir()):
        print(f"Output folder {out} already has files: choose a new -o path or delete it first")
        exit(1)
    rng = random.Random(seed)
    counts = defaultdict(int)

    def save(image, crop, split, cls, name):
        dest = out / split / cls / name
        dest.parent.mkdir(parents=True, exist_ok=True)
        image.crop(crop).save(dest, quality=95)
        counts[(split, cls)] += 1

    # UAVSwarm's own split: train/ sequences -> train, test/ sequences -> val.
    for split_in, split_out in (("train", "train"), ("test", "val")):
        sequences = sorted(p for p in (src / split_in).iterdir() if (p / "gt" / "gt.txt").is_file())
        for seq in sequences:
            info = configparser.ConfigParser()
            info.read(seq / "seqinfo.ini")
            img_dir = seq / info.get("Sequence", "imDir", fallback="img1")
            ext = info.get("Sequence", "imExt", fallback=".jpg")
            boxes = _read_gt(seq)

            for frame in sorted(boxes)[::frame_step]:
                path = img_dir / f"{frame:06d}{ext}"
                if not path.is_file():
                    continue
                image = Image.open(path).convert("RGB")
                img_w, img_h = image.size
                drone_boxes = [(x, y, x + w, y + h) for x, y, w, h in boxes[frame]]
                sizes = []

                # Drones: square crop, crop_scale x the box (at least min_crop px) for context.
                for i, (x, y, w, h) in enumerate(boxes[frame]):
                    side = max(min_crop, int(max(w, h) * crop_scale))
                    crop = _square_box(x + w / 2, y + h / 2, side, img_w, img_h)
                    save(image, crop, split_out, "drone", f"{seq.name}_{frame:06d}_{i}.jpg")
                    sizes.append(crop[2] - crop[0])

                # Background: same crop sizes as this frame's drones, touching no drone.
                for i in range(round(len(sizes) * bg_ratio)):
                    side = rng.choice(sizes)
                    for _ in range(30):
                        crop = _square_box(rng.uniform(0, img_w), rng.uniform(0, img_h),
                                           side, img_w, img_h)
                        if not _overlaps(crop, drone_boxes):
                            save(image, crop, split_out, "background", f"{seq.name}_{frame:06d}_{i}.jpg")
                            break
            if verbose:
                print(f"  {split_in}/{seq.name} done")

    # Optional birds: a folder of bird photos (or train/ + val/ inside it), split 80/20 if flat.
    if bird_dir:
        bird_dir = Path(bird_dir)
        if (bird_dir / "train").is_dir() and (bird_dir / "val").is_dir():
            groups = {s: [p for p in (bird_dir / s).rglob("*") if p.suffix.lower() in IMAGE_EXTENSIONS]
                      for s in ("train", "val")}
        else:
            photos = sorted(p for p in bird_dir.rglob("*") if p.suffix.lower() in IMAGE_EXTENSIONS)
            rng.shuffle(photos)
            n_val = max(1, int(len(photos) * 0.2))
            groups = {"val": photos[:n_val], "train": photos[n_val:]}
        for split_out, photos in groups.items():
            dest_dir = out / split_out / "bird"
            dest_dir.mkdir(parents=True, exist_ok=True)
            for i, photo in enumerate(photos):
                shutil.copy2(photo, dest_dir / f"{i:06d}_{photo.name}")
                counts[(split_out, "bird")] += 1

    print(f"\nPrepared dataset in {out}")
    for split_out in ("train", "val"):
        summary = "  ".join(f"{c}={n}" for (s, c), n in sorted(counts.items()) if s == split_out)
        print(f"  {split_out}: {summary}")
    if not bird_dir:
        print("  No --bird-dir given: the model learns drone vs background (sky/scenery), not birds.")


if __name__ == "__main__":
    parser = argparse.ArgumentParser(
        prog="prepare_uavswarm",
        description="Turn the UAVSwarm tracking dataset into a drone/background(/bird) "
                    "classification dataset for mobilenet_v3.py.")
    parser.add_argument("--uavswarm", type=Path, required=True,
                        help="UAVSwarm-dataset-master folder (contains train/ and test/)")
    parser.add_argument("-o", "--output", type=Path, required=True,
                        help="Folder to write the new dataset to (must be new or empty)")
    parser.add_argument("--bird-dir", type=Path, help="Optional folder of bird photos to add a 'bird' class")
    parser.add_argument("--frame-step", type=int, default=10,
                        help="Use every Nth video frame; neighbouring frames are near-duplicates")
    parser.add_argument("--crop-scale", type=float, default=2.0,
                        help="Drone crop size as a multiple of its box, for context")
    parser.add_argument("--min-crop", type=int, default=32, help="Smallest crop in pixels")
    parser.add_argument("--bg-ratio", type=float, default=1.0, help="Background crops per drone crop")
    parser.add_argument("--seed", type=int, default=42)
    parser.add_argument("-v", "--verbose", action="store_true", help="Print progress per sequence")
    args = parser.parse_args()

    if not (args.uavswarm / "train").is_dir() or not (args.uavswarm / "test").is_dir():
        print(f"UAVSwarm folder not found (needs train/ and test/ inside): {args.uavswarm}")
        exit(1)
    if args.bird_dir is not None and not args.bird_dir.is_dir():
        print(f"Bird folder does not exist: {args.bird_dir}")
        exit(1)

    prepare_uavswarm(args.uavswarm, args.output, args.bird_dir, args.frame_step,
                     args.crop_scale, args.min_crop, args.bg_ratio, args.seed, args.verbose)
