"""Builds the dataset: MNIST digits 1-4, EMNIST ByClass A-C, the tablet drawings and (CNN v2)
the camera photos of real labels (<tablet>/camera/{raw,mnist}/<class>/, from capture_node).

Every image goes through the same to_mnist() as the tablet drawings, so all sources are
framed the same way (ink cropped, fitted in 20x20, centre of mass in the middle of 28x28).
"""
import random
import sys
from collections import defaultdict
from pathlib import Path

import cv2
import numpy as np
import torch
import torchvision

from model import CLASSES

sys.path.insert(0, str(Path(__file__).resolve().parent.parent / "tools" / "handwriting"))
from imaging import to_mnist  # noqa: E402

MNIST_DIGITS = {1: 0, 2: 1, 3: 2, 4: 3}         # MNIST label -> our class index
EMNIST_LETTERS = {10: 4, 11: 5, 12: 6}          # EMNIST ByClass: 10..35 = uppercase A..Z


def _pick(images, labels, mapping, per_class, rng):
    """Up to per_class random images of each wanted class, prepared with to_mnist()."""
    xs, ys = [], []
    for src, dst in mapping.items():
        idx = np.flatnonzero(labels == src)
        idx = rng.choice(idx, min(per_class, len(idx)), replace=False)
        xs += [to_mnist(images[i]) for i in idx]
        ys += [dst] * len(idx)
    return xs, ys


def public(root, per_class, train, rng):
    m = torchvision.datasets.MNIST(root, train=train)
    e = torchvision.datasets.EMNIST(root, split="byclass", train=train)
    e_images = e.data.numpy().transpose(0, 2, 1)    # EMNIST is stored transposed
    x1, y1 = _pick(m.data.numpy(), m.targets.numpy(), MNIST_DIGITS, per_class, rng)
    x2, y2 = _pick(e_images, e.targets.numpy(), EMNIST_LETTERS, per_class, rng)
    return x1 + x2, y1 + y2


def tablet(folder, skipped=None):
    """Tablet drawings: list of (image, class, writer, file).

    raw/ is what people review, so a drawing whose raw/ copy was deleted by hand is skipped
    (its file names are added to `skipped`).
    """
    out, root = [], Path(folder).expanduser()
    for c, name in enumerate(CLASSES):
        for f in sorted((root / "mnist" / name).glob("*.png")):
            if not (root / "raw" / name / f.name).exists():
                if skipped is not None:
                    skipped.append(f"{name}/{f.name}")
                continue
            writer = f.stem.split("_", 3)[3]        # <date>_<time>_<usec>_<writer>
            out.append((cv2.imread(str(f), cv2.IMREAD_GRAYSCALE), c, writer, f.name))
    return out


def stress_list(path):
    """{"<label>/<file>": category} from stress.txt (lowercase, decorated, junk)."""
    out = {}
    for line in Path(path).read_text().splitlines():
        if line.strip() and not line.startswith("#"):
            category, name = line.split()
            out[name] = category
    return out


def to_tensors(xs, ys):
    x = torch.from_numpy(np.stack(xs)).float().div_(255).unsqueeze(1)
    return x, torch.tensor(ys)


def split(items, share, seed):
    """Per class: shuffle, first `share` to validation."""
    by = defaultdict(list)
    for s in items:
        by[s[1]].append(s)
    train, val = [], []
    shuffle = random.Random(seed).shuffle
    for c in sorted(by):
        group = by[c]
        shuffle(group)
        n_val = round(len(group) * share)
        val += group[:n_val]
        train += group[n_val:]
    return train, val


def build(datasets_dir, tablet_dir, holdout, per_class, per_class_val, val_share, seed, stress_file,
          camera_dir=None, camera_val_share=0.3, camera_junk=None):
    rng = np.random.default_rng(seed)
    pub_train = public(datasets_dir, per_class, True, rng)
    pub_val = public(datasets_dir, per_class_val, False, rng)

    skipped = []
    samples = tablet(tablet_dir, skipped)
    special = stress_list(stress_file)
    category = {i: special.get(f"{CLASSES[s[1]]}/{s[3]}") for i, s in enumerate(samples)}
    stress = [s for i, s in enumerate(samples) if category[i] in ("lowercase", "decorated")]
    plain = [s for i, s in enumerate(samples) if category[i] is None]     # junk is dropped
    held = [s for s in plain if s[2] == holdout]
    tab_train, tab_val = split([s for s in plain if s[2] != holdout], val_share, seed)

    # camera photos: "none" (not a label) is not a class yet, so only the 7 classes are read.
    # One writer so far, so the split is per class at random; capture_node never saves the
    # same label twice without moving it, so no near-identical photos straddle the split.
    cam = tablet(camera_dir) if camera_dir and (Path(camera_dir).expanduser() / "mnist").exists() else []
    junk = set()
    if camera_junk and Path(camera_junk).exists():
        junk = {l.strip() for l in Path(camera_junk).read_text().splitlines()
                if l.strip() and not l.startswith("#")}
    cam_junk = [s for s in cam if f"{CLASSES[s[1]]}/{s[3]}" in junk]
    cam = [s for s in cam if f"{CLASSES[s[1]]}/{s[3]}" not in junk]
    cam_train, cam_val = split(cam, camera_val_share, seed) if cam else ([], [])

    def pack(items):
        return to_tensors([s[0] for s in items], [s[1] for s in items]) if items else None

    return {
        "public_train": to_tensors(*pub_train),
        "public_val": to_tensors(*pub_val),
        "tablet_train": pack(tab_train),
        "tablet_val": pack(tab_val),
        "camera_train": pack(cam_train),
        "camera_val": pack(cam_val),
        "camera_writers": sorted({s[2] for s in cam}),
        "camera_junk": len(cam_junk),
        "holdout": pack(held),
        "stress": pack(stress),
        "holdout_files": [s[3] for s in held],
        "excluded": {c: sum(1 for v in category.values() if v == c) for c in ("lowercase", "decorated", "junk")},
        "writers": sorted({s[2] for s in samples}),
        "skipped": skipped,
    }
