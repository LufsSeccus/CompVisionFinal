"""Labelled image folders on disk.

    <root>/raw/<label>/<time>_<writer>.png      280x280, as drawn
    <root>/mnist/<label>/<time>_<writer>.png    28x28, MNIST-style

Either folder loads directly with torchvision ``ImageFolder`` or Keras
``image_dataset_from_directory``. The files are the only record, so bad samples
can be deleted by hand.
"""
from __future__ import annotations

import re
from collections import Counter
from datetime import datetime
from pathlib import Path

import imaging

UNLABELED = "unlabeled"
_NAME = re.compile(r"[\w-]{1,32}")      # no dots or slashes: names become paths


def check_name(value, default: str) -> str:
    """Validate a label / writer name; an empty value becomes the default."""
    if value is None or value == "":
        return default
    if not isinstance(value, str) or not _NAME.fullmatch(value):
        raise ValueError("names may only use letters, digits, '_' and '-' (max 32)")
    return value


class Dataset:
    def __init__(self, root: Path):
        self.root = Path(root).expanduser().resolve()
        self.counts = Counter(p.parent.name for p in self.root.glob("raw/*/*.png"))
        self._session: dict[str, str] = {}      # sample id -> label, saved by this run

    def _paths(self, sample_id: str, label: str) -> list[Path]:
        return [self.root / kind / label / f"{sample_id}.png" for kind in ("raw", "mnist")]

    def save(self, raw, mnist, label: str, writer: str) -> str:
        sample_id = f"{datetime.now():%Y%m%d_%H%M%S_%f}_{writer}"
        for path, img in zip(self._paths(sample_id, label), (raw, mnist)):
            path.parent.mkdir(parents=True, exist_ok=True)
            path.write_bytes(imaging.png(img))
        self._session[sample_id] = label
        self.counts[label] += 1
        return sample_id

    def undo(self, sample_id: str) -> bool:
        """Delete a sample. Only samples saved by this run can be deleted."""
        label = self._session.pop(sample_id, None)
        if label is None:
            return False
        for path in self._paths(sample_id, label):
            path.unlink(missing_ok=True)
        self.counts[label] -= 1
        return True
