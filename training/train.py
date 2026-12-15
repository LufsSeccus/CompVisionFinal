"""Train CNN v1 and write weights, ONNX model, metrics and figures.

    source ~/venvs/cv/bin/activate
    python training/train.py                     # defaults: see --help
"""
import argparse
import csv
import json
import time
from pathlib import Path

import cv2
import numpy as np
import torch
import torch.nn.functional as F

import data
import figures
from augment import augment
from model import CLASSES, CnnV1


def predict(model, x, batch=1024):
    model.eval()
    with torch.no_grad():
        return torch.cat([model(x[i:i + batch]) for i in range(0, len(x), batch)])


def evaluate(model, split):
    x, y = split
    logits = predict(model, x)
    return {"loss": F.cross_entropy(logits, y).item(),
            "acc": (logits.argmax(1) == y).float().mean().item()}


def export_onnx(model, path):
    """Export for OpenCV's dnn module (which cannot parse Identity nodes)."""
    import onnx
    from onnx import numpy_helper
    torch.onnx.export(model, torch.zeros(1, 1, 28, 28), path, dynamo=False, opset_version=13,
                      input_names=["image"], output_names=["logits"])
    m = onnx.load(path)
    inits = {i.name: i for i in m.graph.initializer}
    for node in [n for n in m.graph.node if n.op_type == "Identity" and n.input[0] in inits]:
        copy = numpy_helper.from_array(numpy_helper.to_array(inits[node.input[0]]), node.output[0])
        m.graph.initializer.append(copy)       # the exporter shares equal tensors via Identity
        m.graph.node.remove(node)
    onnx.checker.check_model(m)
    onnx.save(m, path)


def confusion(y_true, y_pred, n=len(CLASSES)):
    m = np.zeros((n, n), int)
    np.add.at(m, (y_true, y_pred), 1)
    return m


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--datasets", default="~/datasets", help="MNIST / EMNIST folder")
    ap.add_argument("--tablet", default="~/handwriting_data", help="tablet drawings")
    ap.add_argument("--holdout", default="HumongousDih", help="writer kept out of training for the test")
    ap.add_argument("--per-class", type=int, default=3000, help="public training images per class")
    ap.add_argument("--per-class-val", type=int, default=500, help="public validation images per class")
    ap.add_argument("--tablet-repeat", type=int, default=10, help="how often each tablet image is used per epoch")
    ap.add_argument("--stress", default=str(Path(__file__).parent / "stress.txt"),
                    help="drawings kept out of training (lowercase/decorated = stress test, junk = unused)")
    ap.add_argument("--max-angle", type=float, default=25.0,
                    help="random rotation in training, degrees (180 = any angle)")
    ap.add_argument("--epochs", type=int, default=20)
    ap.add_argument("--batch", type=int, default=128)
    ap.add_argument("--lr", type=float, default=1e-3)
    ap.add_argument("--target-acc", type=float, default=0.99, help="accuracy wanted on accepted labels")
    ap.add_argument("--seed", type=int, default=0)
    ap.add_argument("--out", default=str(Path(__file__).parent / "runs" / "v1"))
    args = ap.parse_args()

    torch.manual_seed(args.seed)
    out = Path(args.out)
    out.mkdir(parents=True, exist_ok=True)
    t0 = time.time()
    d = data.build(Path(args.datasets).expanduser(), args.tablet, args.holdout, args.per_class,
                   args.per_class_val, 0.2, args.seed, args.stress)
    xt = torch.cat([d["public_train"][0]] + [d["tablet_train"][0]] * args.tablet_repeat)
    yt = torch.cat([d["public_train"][1]] + [d["tablet_train"][1]] * args.tablet_repeat)
    val = {k: d[k] for k in ("public_val", "tablet_val", "holdout", "stress") if d[k] is not None}
    sizes = {"public_train": len(d["public_train"][1]), "tablet_train": len(d["tablet_train"][1]),
             **{k: len(v[1]) for k, v in val.items()}}
    print(f"data ready in {time.time() - t0:.0f} s: {sizes}, writers {d['writers']}", flush=True)
    print(f"kept out of training: {d['excluded']}", flush=True)
    if d["skipped"]:
        print(f"skipped {len(d['skipped'])} tablet drawings deleted from raw/: {d['skipped']}", flush=True)

    model = CnnV1()
    n_params = sum(p.numel() for p in model.parameters())
    opt = torch.optim.Adam(model.parameters(), lr=args.lr)
    steps = args.epochs * ((len(yt) + args.batch - 1) // args.batch)
    sched = torch.optim.lr_scheduler.CosineAnnealingLR(opt, T_max=steps)
    print(f"CNN v1: {n_params:,} parameters, {len(yt):,} training images per epoch", flush=True)

    # model selection on validation only (the held-out writer is never looked at here)
    val_x = torch.cat([val["public_val"][0], val["tablet_val"][0]])
    val_y = torch.cat([val["public_val"][1], val["tablet_val"][1]])
    history, best = [], (-1.0, None)
    for epoch in range(1, args.epochs + 1):
        model.train()
        t = time.time()
        order = torch.randperm(len(yt))
        loss_sum = correct = 0
        for i in range(0, len(yt), args.batch):
            idx = order[i:i + args.batch]
            x, y = augment(xt[idx].clone(), args.max_angle), yt[idx]
            logits = model(x)
            loss = F.cross_entropy(logits, y)
            opt.zero_grad()
            loss.backward()
            opt.step()
            sched.step()
            loss_sum += loss.item() * len(y)
            correct += (logits.argmax(1) == y).sum().item()
        row = {"epoch": epoch, "train_loss": loss_sum / len(yt), "train_acc": correct / len(yt),
               **{f"{k}_{m}": v for k, s in (("val", (val_x, val_y)),) for m, v in evaluate(model, s).items()},
               **{f"{k}_acc": evaluate(model, val[k])["acc"] for k in ("public_val", "tablet_val")},
               "seconds": time.time() - t}
        history.append(row)
        if row["val_acc"] > best[0]:
            best = (row["val_acc"], epoch)
            torch.save(model.state_dict(), out / "best.pt")
        print(f"epoch {epoch:2d}  train loss {row['train_loss']:.3f} acc {row['train_acc']:.3f}  "
              f"val loss {row['val_loss']:.3f} acc {row['val_acc']:.4f} "
              f"(public {row['public_val_acc']:.4f}, tablet {row['tablet_val_acc']:.4f})  "
              f"{row['seconds']:.0f} s", flush=True)

    with open(out / "history.csv", "w", newline="") as f:
        w = csv.DictWriter(f, fieldnames=list(history[0]))
        w.writeheader()
        w.writerows(history)

    # ---- final evaluation of the best epoch ----
    model.load_state_dict(torch.load(out / "best.pt"))
    model.eval()
    results, probs = {}, {}
    for name, (x, y) in val.items():
        p = predict(model, x).softmax(1)
        probs[name] = (p, y)
        pred = p.argmax(1)
        results[name] = {"n": len(y), "acc": (pred == y).float().mean().item(),
                         "confusion": confusion(y.numpy(), pred.numpy()).tolist()}

    # reject threshold: lowest confidence whose accepted validation labels reach the target
    pv = torch.cat([probs["public_val"][0], probs["tablet_val"][0]])
    yv = torch.cat([probs["public_val"][1], probs["tablet_val"][1]])
    conf, ok = pv.max(1).values, pv.argmax(1) == yv
    grid = [round(t, 3) for t in np.arange(0.30, 1.0, 0.01)] + [0.995, 0.999]

    def at(c, k, t):
        keep = c >= t
        return {"threshold": t, "accepted_acc": ok_acc(k, keep), "rejected": 1 - keep.float().mean().item()}

    def ok_acc(k, keep):
        return k[keep].float().mean().item() if keep.any() else 1.0

    curve = [at(conf, ok, t) for t in grid]
    chosen = next((c["threshold"] for c in curve if c["accepted_acc"] >= args.target_acc), grid[-1])
    hp, hy = probs["holdout"]
    hc, hok = hp.max(1).values, hp.argmax(1) == hy
    results["threshold"] = {"chosen": chosen, "target_acc": args.target_acc,
                            "validation": at(conf, ok, chosen), "holdout": at(hc, hok, chosen)}

    # ---- ONNX export, checked with OpenCV (what the ROS node could use) ----
    onnx_ok = None
    try:
        export_onnx(model, str(out / "model.onnx"))
        net = cv2.dnn.readNetFromONNX(str(out / "model.onnx"))
        sample = val["holdout"][0][:16].numpy()
        net.setInput(sample)
        onnx_ok = float(np.abs(net.forward() - predict(model, val["holdout"][0][:16]).numpy()).max())
        print(f"ONNX export ok, max difference OpenCV vs PyTorch: {onnx_ok:.2e}")
    except Exception as e:                          # keep the run even if export fails
        print(f"ONNX export failed: {e}")

    summary = {"classes": CLASSES, "parameters": n_params, "args": vars(args), "sizes": sizes, "skipped_tablet": d["skipped"], "excluded_tablet": d["excluded"],
               "best_epoch": best[1], "train_minutes": round((time.time() - t0) / 60, 1),
               "onnx_max_diff": onnx_ok, "results": results, "threshold_curve": curve}
    (out / "metrics.json").write_text(json.dumps(summary, indent=1))

    # ---- suspects: tablet drawings the model finds least like their label ----
    tab = data.tablet(args.tablet)
    tx, ty = data.to_tensors([t[0] for t in tab], [t[1] for t in tab])
    p_true = predict(model, tx).softmax(1)[torch.arange(len(ty)), ty]
    order = p_true.argsort()[:30].tolist()
    suspects = [{"file": f"{CLASSES[tab[i][1]]}/{tab[i][3]}", "p_label": round(p_true[i].item(), 4),
                 "predicted": CLASSES[predict(model, tx[i:i + 1]).argmax().item()]} for i in order]
    with open(out / "suspects.csv", "w", newline="") as f:
        w = csv.DictWriter(f, fieldnames=list(suspects[0]))
        w.writeheader()
        w.writerows(suspects)
    summary["suspects"] = suspects[:15]
    (out / "metrics.json").write_text(json.dumps(summary, indent=1))

    figures.all(model, history, results, curve, chosen, val, d["holdout_files"], probs, out)
    figures.suspects(tx[order[:24], 0], suspects[:24], out)
    print(f"\nbest epoch {best[1]}  " + "  ".join(f"{k} {v['acc']:.4f} (n={v['n']})"
          for k, v in results.items() if "acc" in v))
    print(f"reject threshold {chosen}: validation {results['threshold']['validation']}, "
          f"holdout {results['threshold']['holdout']}")
    print(f"done in {(time.time() - t0) / 60:.1f} min -> {out}")


if __name__ == "__main__":
    main()
