"""Draw the CNN with a real drawing flowing through it -> docs/cnn_diagram.{png,pdf}.

    source ~/venvs/cv/bin/activate
    python training/cnn_diagram.py                      # model runs/v1-rot, a tablet 'B'
    python training/cnn_diagram.py --run v1 --label A
"""
import argparse
from pathlib import Path

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt  # noqa: E402
import numpy as np  # noqa: E402
import torch  # noqa: E402
from matplotlib.patches import FancyArrowPatch, Rectangle  # noqa: E402

import data  # noqa: E402
from figures import BLUE, GRID, SEQ, TEXT, TEXT2  # noqa: E402
from model import CLASSES, MEAN, STD, CnnV1  # noqa: E402

W, H = 16.0, 8.2                       # figure size, inches
OTHER = "#c9c9c9"                      # bars of the classes not chosen


def pick_sample(model, label, stress_file, tablet_dir):
    """The tablet drawing of `label` the model is most sure about (not a stress-test drawing)."""
    skip = data.stress_list(stress_file)
    c = CLASSES.index(label)
    items = [t for t in data.tablet(tablet_dir) if t[1] == c and f"{label}/{t[3]}" not in skip]
    x, _ = data.to_tensors([t[0] for t in items], [t[1] for t in items])
    with torch.no_grad():
        p = model(x).softmax(1)[:, c]
    return x[p.argmax()]


def trace(model, x):
    """Activations after each ReLU / pooling of the feature extractor, then FC outputs."""
    acts = []
    h = ((x[None] - MEAN) / STD)
    with torch.no_grad():
        for layer in model.features:
            h = layer(h)
            if isinstance(layer, (torch.nn.ReLU, torch.nn.MaxPool2d)):
                acts.append(h[0].numpy())
        flat = h.flatten(1)
        fc = torch.relu(model.classifier[1](flat))
        probs = model.classifier[4](fc).softmax(1)[0]
    return acts, flat[0].numpy(), fc[0].numpy(), probs.numpy()


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--run", default="v1-rot")
    ap.add_argument("--label", default="B", choices=CLASSES)
    ap.add_argument("--tablet", default="~/handwriting_data")
    ap.add_argument("--out", default=str(Path(__file__).resolve().parents[1] / "docs" / "cnn_diagram"))
    args = ap.parse_args()
    here = Path(__file__).parent

    model = CnnV1()
    model.load_state_dict(torch.load(here / "runs" / args.run / "best.pt"))
    model.eval()
    x = pick_sample(model, args.label, here / "stress.txt", args.tablet)
    acts, flat, fc, probs = trace(model, x)
    # acts: relu1 relu2 pool1 relu3 relu4 pool2
    params = {name: sum(p.numel() for p in m.parameters()) for name, m in (
        ("b1", model.features[0:6]), ("b2", model.features[7:13]),
        ("fc1", model.classifier[1]), ("fc2", model.classifier[4]))}
    total = sum(p.numel() for p in model.parameters())

    fig = plt.figure(figsize=(W, H))

    def axes(x0, y0, w, h):
        a = fig.add_axes([x0 / W, y0 / H, w / W, h / H])
        a.set_xticks([])
        a.set_yticks([])
        for s in a.spines.values():
            s.set_color("#9a9a9a")
            s.set_linewidth(0.6)
        return a

    def text(x0, y0, s, **kw):
        kw.setdefault("color", TEXT)
        kw.setdefault("fontsize", 10)
        fig.text(x0 / W, y0 / H, s, **kw)

    def arrow(x0, x1, y0, label=None):
        fig.patches.append(FancyArrowPatch((x0 / W, y0 / H), (x1 / W, y0 / H), transform=fig.transFigure,
                                           arrowstyle="-|>", mutation_scale=14, color=TEXT2, linewidth=1.2))
        if label:
            text((x0 + x1) / 2, y0 + 0.12, label, ha="center", va="bottom", fontsize=8.5, color=TEXT2)

    def stack(x0, y0, size, maps, n=6, step=0.13):
        """The n most active channels, drawn as a deck of cards (back to front)."""
        idx = np.argsort(maps.mean((1, 2)))[::-1][:n][::-1]
        for k, c in enumerate(idx):
            a = axes(x0 + k * step, y0 + k * step, size, size)
            a.imshow(maps[c], cmap=SEQ, vmin=0, vmax=max(maps[c].max(), 1e-6))
        return x0 + (n - 1) * step + size

    def caption(xc, lines, y0=2.6):
        text(xc, y0, lines[0], ha="center", va="top", fontsize=10.5, fontweight="bold")
        text(xc, y0 - 0.27, "\n".join(lines[1:]), ha="center", va="top", fontsize=9, color=TEXT2,
             linespacing=1.45)

    yc = 4.4                                       # centre line of the main row
    text(0.35, H - 0.45, "How the CNN reads a handwritten label", fontsize=16, fontweight="bold", va="top")
    text(0.35, H - 0.85, f"Model {args.run}: {total:,} learned parameters. A real tablet drawing of "
         f"'{args.label}' goes through the trained network.\nThe blue squares are its actual feature maps "
         "(darker = stronger response; the 6 most active channels of each stage).",
         fontsize=10, color=TEXT2, va="top")

    # ---- input, with the 3x3 window ----
    a = axes(0.35, yc - 0.85, 1.7, 1.7)
    img = x[0].numpy()
    a.imshow(img, cmap="gray", vmin=0, vmax=1)
    # the layer-1 filter with the strongest response, and where in the image it responds most
    w1 = model.features[0].weight.detach()[:, 0].numpy()
    f = int(acts[0].reshape(len(acts[0]), -1).max(1).argmax())
    r, c = np.unravel_index(acts[0][f].argmax(), acts[0][f].shape)
    r, c = int(np.clip(r, 1, 26)), int(np.clip(c, 1, 26))
    a.add_patch(Rectangle((c - 1.5, r - 1.5), 3, 3, fill=False, edgecolor=BLUE, linewidth=2))
    caption(1.2, ["Input", "28×28×1 grey image", "white ink on black", "(after to_mnist)"])

    # filter inset: one learned 3x3 filter of layer 1
    k = w1[f]
    fa = axes(0.35, 0.3, 1.0, 1.0)
    lim = np.abs(k).max()
    fa.imshow(k, cmap="RdBu_r", vmin=-lim, vmax=lim)
    for i in range(3):
        for j in range(3):
            fa.text(j, i, f"{k[i, j]:+.2f}", ha="center", va="center", fontsize=6.5,
                    color="#ffffff" if abs(k[i, j]) > 0.6 * lim else TEXT)
    text(1.5, 1.3, "One learned 3×3 filter of layer 1", fontsize=9.5, fontweight="bold", va="top")
    text(1.5, 1.05, "It slides over the whole image. At each spot it multiplies the 9 pixels under it "
         "by its 9 weights (red +, blue −)\nand sums them into one value of a feature map. "
         "The blue square on the input marks where this filter responds most.",
         fontsize=8.5, color=TEXT2, va="top", linespacing=1.4)

    # ---- feature extraction ----
    arrow(2.12, 2.55, yc)
    right = stack(2.6, yc - 1.05, 1.45, acts[1])
    caption(3.65, ["Layers 1–2", "conv 3×3 → BatchNorm → ReLU, twice", "28×28×32",
                   "edges → stroke pieces", f"{params['b1']:,} parameters"])
    arrow(right + 0.08, right + 0.62, yc, "max-pool 2×2")
    x0 = right + 0.68
    right = stack(x0, yc - 0.8, 1.05, acts[4])
    caption(x0 + 0.85, ["Layers 3–4", "conv 3×3 → BatchNorm → ReLU, twice", "14×14×64",
                        "arcs → character parts", f"{params['b2']:,} parameters"])
    arrow(right + 0.08, right + 0.62, yc, "max-pool 2×2")
    x0 = right + 0.68
    right = stack(x0, yc - 0.55, 0.62, acts[5], step=0.1)
    caption(x0 + 0.55, ["Pooled", "7×7×64", "which parts,", "roughly where"])

    # ---- classification ----
    arrow(right + 0.08, right + 0.5, yc, "flatten")
    x0 = right + 0.55
    a = axes(x0, yc - 1.25, 0.2, 2.5)
    a.imshow(flat[:, None], cmap=SEQ, aspect="auto", vmin=0, interpolation="nearest")
    caption(x0 + 0.1, ["Flatten", "3,136 values"])
    arrow(x0 + 0.28, x0 + 1.2, yc)
    x0 += 1.25
    a = axes(x0, yc - 1.0, 0.26, 2.0)
    a.imshow(fc[:, None], cmap=SEQ, aspect="auto", vmin=0, interpolation="nearest")
    caption(x0 + 0.13, ["Layer 5", "fully connected", "128 neurons, ReLU,", "dropout 0.5 (training)",
                        f"{params['fc1']:,} parameters"])
    arrow(x0 + 0.34, x0 + 1.05, yc)
    x0 += 1.45
    a = fig.add_axes([x0 / W, (yc - 1.1) / H, 1.9 / W, 2.2 / H])
    best = int(probs.argmax())
    a.barh(range(len(CLASSES)), probs * 100, color=[BLUE if i == best else OTHER for i in range(len(CLASSES))],
           height=0.62)
    a.set_yticks(range(len(CLASSES)), CLASSES)
    a.invert_yaxis()
    a.set_xlim(0, 100)
    a.set_xticks([])
    for s in ("top", "right", "bottom"):
        a.spines[s].set_visible(False)
    a.spines["left"].set_color(GRID)
    a.tick_params(length=0, labelsize=10, colors=TEXT)
    for i, p in enumerate(probs):
        a.text(min(p * 100, 100) + 2, i, f"{p:.1%}" if p >= 0.001 else "<0.1%", va="center", fontsize=8.5,
               color=TEXT if i == best else TEXT2, fontweight="bold" if i == best else "normal")
    caption(x0 + 0.95, ["Layer 6 + softmax", "7 neurons, one per class", "probabilities sum to 100 %",
                        f"{params['fc2']:,} parameters"])
    text(x0 + 0.95, yc + 1.35, f"Answer: {CLASSES[best]}  ({probs[best]:.1%})", ha="center",
         fontsize=11, fontweight="bold", color=TEXT)

    # ---- the two halves ----
    def bracket(x_a, x_b, label):
        y = H - 1.55
        fig.add_artist(plt.Line2D([x_a / W, x_a / W, x_b / W, x_b / W], [(y - 0.1) / H, y / H, y / H, (y - 0.1) / H],
                                  color=TEXT2, linewidth=1))
        text((x_a + x_b) / 2, y + 0.07, label, ha="center", va="bottom", fontsize=10.5, color=TEXT2,
             fontweight="bold")

    bracket(2.6, right, "Feature extraction: what shapes are where")
    bracket(right + 0.55, x0 + 2.4, "Classification: which character is it")

    out = Path(args.out)
    out.parent.mkdir(parents=True, exist_ok=True)
    fig.savefig(out.with_suffix(".png"), dpi=200)
    fig.savefig(out.with_suffix(".pdf"))
    print(f"{out}.png / .pdf: '{args.label}' read as {CLASSES[best]} ({probs[best]:.1%})")


if __name__ == "__main__":
    main()
