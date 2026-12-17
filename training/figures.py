"""Report figures for a training run (PNG, 200 dpi)."""
import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt  # noqa: E402
import numpy as np  # noqa: E402
import torch  # noqa: E402
from matplotlib.colors import LinearSegmentedColormap  # noqa: E402

from model import CLASSES  # noqa: E402

TEXT, TEXT2, GRID = "#191919", "#666666", "#e6e6e6"
BLUE, ORANGE = "#257de0", "#f47230"            # categorical slots 1 and 2
SEQ = LinearSegmentedColormap.from_list("blue", ["#ffffff", "#cce3fd", "#84b9f3", "#338ced",
                                                 "#2370cd", "#1757ac", "#0e3d7e"])
plt.rcParams.update({"font.size": 10, "text.color": TEXT, "axes.labelcolor": TEXT2,
                     "axes.edgecolor": GRID, "xtick.color": TEXT2, "ytick.color": TEXT2,
                     "axes.spines.top": False, "axes.spines.right": False,
                     "axes.titlesize": 11, "axes.titleweight": "bold", "axes.titlelocation": "left"})
NAMES = {"public_val": "MNIST/EMNIST validation", "tablet_val": "Tablet validation",
         "camera_val": "Camera photos validation",
         "holdout": "Held-out writer", "stress": "Stress test (lowercase, decorated)"}


def _grid(ax):
    ax.grid(True, color=GRID, linewidth=0.8)
    ax.set_axisbelow(True)


def _end_labels(ax, ends):
    """Name each line at its right end, nudged apart so labels never overlap."""
    lo, hi = ax.get_ylim()
    gap = (hi - lo) * 0.07
    placed = []
    for y, text, color in sorted(ends):
        y = max([y] + [p + gap for p in placed])
        placed.append(y)
        ax.annotate(text, (1, y), xycoords=("axes fraction", "data"), xytext=(6, 0),
                    textcoords="offset points", va="center", color=TEXT, fontsize=9)
        ax.plot([1.0], [y], marker="s", markersize=6, color=color, transform=ax.get_yaxis_transform(),
                clip_on=False)


def curves(history, out):
    ep = [h["epoch"] for h in history]
    fig, axes = plt.subplots(1, 2, figsize=(10, 3.6), constrained_layout=True)
    for ax, key, title in ((axes[0], "loss", "Loss (cross-entropy)"), (axes[1], "acc", "Accuracy")):
        tr, va = [h[f"train_{key}"] for h in history], [h[f"val_{key}"] for h in history]
        ax.plot(ep, tr, color=BLUE, linewidth=2, label="train (augmented)")
        ax.plot(ep, va, color=ORANGE, linewidth=2, label="validation")
        ax.set_title(title)
        ax.set_xlabel("epoch")
        _grid(ax)
        _end_labels(ax, [(tr[-1], "train", BLUE), (va[-1], "validation", ORANGE)])
        ax.legend(frameon=False, loc="center right" if key == "loss" else "lower right")
    fig.savefig(out / "curves.png", dpi=200)
    plt.close(fig)


def confusions(results, out):
    keys = [k for k in NAMES if k in results]
    fig, axes = plt.subplots(1, len(keys), figsize=(4.2 * len(keys), 4.2), constrained_layout=True)
    for ax, k in zip(np.atleast_1d(axes), keys):
        m = np.array(results[k]["confusion"])
        share = m / np.maximum(m.sum(1, keepdims=True), 1)
        ax.imshow(share, cmap=SEQ, vmin=0, vmax=1)
        for i in range(len(CLASSES)):
            for j in range(len(CLASSES)):
                if m[i, j]:
                    ax.text(j, i, m[i, j], ha="center", va="center", fontsize=9,
                            color="#ffffff" if share[i, j] > 0.5 else TEXT)
        ax.set_xticks(range(len(CLASSES)), CLASSES)
        ax.set_yticks(range(len(CLASSES)), CLASSES)
        ax.set_xlabel("predicted")
        ax.set_ylabel("true")
        ax.tick_params(length=0)
        for s in ax.spines.values():
            s.set_visible(False)
        ax.set_title(f"{NAMES[k]}\naccuracy {results[k]['acc']:.1%}, n = {results[k]['n']}")
    fig.text(0.01, -0.02, "Counts; shading = share of the true class's row.", color=TEXT2, fontsize=9)
    fig.savefig(out / "confusion.png", dpi=200, bbox_inches="tight")
    plt.close(fig)


def threshold(curve, chosen, out):
    t = [c["threshold"] for c in curve]
    fig, ax = plt.subplots(figsize=(6.5, 3.8), constrained_layout=True)
    acc = [100 * c["accepted_acc"] for c in curve]
    rej = [100 * c["rejected"] for c in curve]
    ax.plot(t, acc, color=BLUE, linewidth=2, label="accuracy of accepted labels")
    ax.plot(t, rej, color=ORANGE, linewidth=2, label="labels sent to the reject bin")
    ax.axvline(chosen, color=TEXT2, linewidth=1, linestyle="--")
    ax.annotate(f"chosen {chosen}", (chosen, 50), xytext=(-6, 0), textcoords="offset points",
                ha="right", color=TEXT2, fontsize=9)
    ax.set_xlabel("confidence threshold")
    ax.set_ylabel("%")
    ax.set_title("Reject threshold (validation data)")
    ax.legend(frameon=False, loc="center left")
    _grid(ax)
    fig.savefig(out / "threshold.png", dpi=200)
    plt.close(fig)


def filters(model, out):
    w = model.features[0].weight.detach()[:, 0]            # (32, 3, 3)
    fig, axes = plt.subplots(4, 8, figsize=(8, 4.4), constrained_layout=True)
    for ax, k in zip(axes.flat, w):
        lim = k.abs().max().item()
        ax.imshow(k, cmap="RdBu_r", vmin=-lim, vmax=lim)
        ax.axis("off")
    fig.suptitle("Layer 1: the 32 learned 3×3 filters (red = positive weight, blue = negative)",
                 x=0.01, ha="left", fontsize=11, fontweight="bold")
    fig.savefig(out / "filters_layer1.png", dpi=200)
    plt.close(fig)


def feature_maps(model, x, label, out, n_show=8):
    """One sample through the network: the first channels after each conv block."""
    model.eval()
    acts, h = [], x[None]
    with torch.no_grad():
        h = (h - 0.13) / 0.30
        for layer in model.features:
            h = layer(h)
            if isinstance(layer, torch.nn.ReLU):
                acts.append(h[0])
    fig, axes = plt.subplots(len(acts), n_show + 1, figsize=(10, 6), constrained_layout=True)
    for r, a in enumerate(acts):
        axes[r, 0].imshow(x[0], cmap="gray")
        axes[r, 0].set_title("input" if r == 0 else "", fontsize=9)
        axes[r, 0].set_ylabel(f"layer {r + 1}\n{a.shape[1]}×{a.shape[2]}", rotation=0, ha="right",
                              va="center", fontsize=9)
        for c in range(n_show):
            axes[r, c + 1].imshow(a[c], cmap="magma")
        for ax in axes[r]:
            ax.set_xticks([])
            ax.set_yticks([])
            for s in ax.spines.values():
                s.set_visible(False)
    fig.suptitle(f"Feature maps of a '{label}' (first {n_show} channels of each layer, bright = strong)",
                 x=0.01, ha="left", fontsize=11, fontweight="bold")
    fig.savefig(out / "feature_maps.png", dpi=200)
    plt.close(fig)


def mistakes(probs, val, holdout_files, out, max_n=40):
    rows = []
    for k in ("camera_val", "tablet_val", "holdout", "stress"):
        if k not in probs:
            continue
        p, y = probs[k]
        conf, pred = p.max(1)
        for i in torch.nonzero(pred != y).flatten().tolist():
            rows.append((val[k][0][i, 0], CLASSES[y[i]], CLASSES[pred[i]], conf[i].item(), NAMES[k]))
    if not rows:
        return
    rows = rows[:max_n]
    cols = min(8, len(rows))
    r = (len(rows) + cols - 1) // cols
    fig, axes = plt.subplots(r, cols, figsize=(1.4 * cols, 1.75 * r), constrained_layout=True, squeeze=False)
    for ax in axes.flat:
        ax.axis("off")
    for ax, (img, t, pr, c, src) in zip(axes.flat, rows):
        ax.imshow(img, cmap="gray")
        ax.set_title(f"true {t} → {pr}\n{c:.0%}", fontsize=8)
    fig.suptitle("Wrong predictions (camera and tablet validation, held-out writer, stress test)",
                 x=0.01, ha="left", fontsize=11, fontweight="bold")
    fig.savefig(out / "mistakes.png", dpi=200)
    plt.close(fig)


def suspects(images, rows, out):
    cols = 8
    r = (len(rows) + cols - 1) // cols
    fig, axes = plt.subplots(r, cols, figsize=(1.5 * cols, 1.9 * r), constrained_layout=True, squeeze=False)
    for ax in axes.flat:
        ax.axis("off")
    for ax, img, row in zip(axes.flat, images, rows):
        ax.imshow(img, cmap="gray")
        label = row["file"].split("/")[0]
        ax.set_title(f"filed as {label}: {row['p_label']:.0%}\nlooks like {row['predicted']}", fontsize=8)
    fig.suptitle("Tablet drawings least like their label (check these in raw/, see suspects.csv)",
                 x=0.01, ha="left", fontsize=11, fontweight="bold")
    fig.savefig(out / "suspects.png", dpi=200)
    plt.close(fig)


def all(model, history, results, curve, chosen, val, holdout_files, probs, out):
    curves(history, out)
    confusions(results, out)
    threshold(curve, chosen, out)
    filters(model, out)
    x, y = val["holdout"]
    b = (y == CLASSES.index("B")).nonzero().flatten()
    i = b[0].item() if len(b) else 0
    feature_maps(model, x[i], CLASSES[y[i]], out)
    mistakes(probs, val, holdout_files, out)
