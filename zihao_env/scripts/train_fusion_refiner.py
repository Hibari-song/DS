#!/usr/bin/env python3
import argparse
import os
import time
import numpy as np

try:
    import torch
    import torch.nn as nn
    import torch.optim as optim
except Exception:
    torch = None

from fusion_refiner_model import FusionRefinerNet


def load_frames(path):
    data = np.load(path)
    frames = data["frames"].astype(np.int16)
    return frames


def prepare_sample(frames, idx, history, target_window, patch_size=0):
    h, w = frames.shape[1], frames.shape[2]
    if patch_size > 0 and h > patch_size and w > patch_size:
        r0 = np.random.randint(0, h - patch_size + 1)
        c0 = np.random.randint(0, w - patch_size + 1)
        ph = patch_size
        pw = patch_size
    else:
        r0, c0, ph, pw = 0, 0, h, w

    start = idx - history + 1
    window_start = max(0, idx - target_window + 1)

    stack = []
    for k in range(start, idx + 1):
        f = frames[k][r0:r0 + ph, c0:c0 + pw]
        unknown = (f < 0).astype(np.float32)
        val = f.astype(np.float32)
        val = np.where(unknown > 0, 50.0, val) / 100.0
        stack.append(val)
        stack.append(unknown)

    stack = np.stack(stack, axis=0)

    target_frames = frames[window_start:idx + 1, r0:r0 + ph, c0:c0 + pw].astype(np.float32)
    unknown_mask = (target_frames < 0).astype(np.float32)
    val = np.where(unknown_mask > 0, 50.0, target_frames)
    val = val / 100.0

    known = 1.0 - unknown_mask
    known_sum = known.sum(axis=0)
    target = np.where(
        known_sum > 0,
        (val * known).sum(axis=0) / np.maximum(1.0, known_sum),
        0.5,
    )
    target_mask = (known_sum > 0).astype(np.float32)

    return stack, target, target_mask


def train(args):
    if torch is None:
        raise RuntimeError("PyTorch not installed. Please install torch to train.")

    frames = load_frames(args.data)
    indices = list(range(args.history - 1, frames.shape[0]))
    if len(indices) < 10:
        raise RuntimeError("Dataset too small, collect more frames.")

    split = int(len(indices) * (1.0 - args.val_split))
    train_set = indices[:split]
    val_set = indices[split:]

    in_ch = args.history * 2
    model = FusionRefinerNet(in_channels=in_ch)
    device = torch.device(args.device)
    model.to(device)

    optimizer = optim.Adam(model.parameters(), lr=args.lr)
    bce = nn.BCELoss(reduction="none")

    for epoch in range(1, args.epochs + 1):
        model.train()
        total_loss = 0.0
        if args.train_samples > 0 and len(train_set) > args.train_samples:
            train_idx = np.random.choice(train_set, size=args.train_samples, replace=False)
        else:
            train_idx = train_set
        for idx in train_idx:
            stack, target, mask = prepare_sample(
                frames, idx, args.history, args.target_window, args.patch_size
            )
            x = torch.from_numpy(stack).unsqueeze(0).to(device)
            y = torch.from_numpy(target).unsqueeze(0).unsqueeze(0).to(device)
            m = torch.from_numpy(mask).unsqueeze(0).unsqueeze(0).to(device)

            pred = model(x)
            loss_map = bce(pred, y) * m
            loss = loss_map.sum() / (m.sum() + 1e-6)

            optimizer.zero_grad()
            loss.backward()
            optimizer.step()
            total_loss += float(loss.item())

        avg_loss = total_loss / max(1, len(train_set))

        model.eval()
        with torch.no_grad():
            fp = fn = tp = tn = 0
            val_loss = 0.0
            if args.val_samples > 0 and len(val_set) > args.val_samples:
                eval_idx = np.random.choice(val_set, size=args.val_samples, replace=False)
            else:
                eval_idx = val_set
            for idx in eval_idx:
                stack, target, mask = prepare_sample(
                    frames, idx, args.history, args.target_window, args.patch_size
                )
                x = torch.from_numpy(stack).unsqueeze(0).to(device)
                y = torch.from_numpy(target).unsqueeze(0).unsqueeze(0).to(device)
                m = torch.from_numpy(mask).unsqueeze(0).unsqueeze(0).to(device)
                pred = model(x)
                loss_map = bce(pred, y) * m
                loss = loss_map.sum() / (m.sum() + 1e-6)
                val_loss += float(loss.item())

                pred_bin = (pred > 0.5).float()
                y_bin = (y > 0.5).float()
                mask_bool = (m > 0.5)

                fp += int(((pred_bin == 1) & (y_bin == 0) & mask_bool).sum().item())
                fn += int(((pred_bin == 0) & (y_bin == 1) & mask_bool).sum().item())
                tp += int(((pred_bin == 1) & (y_bin == 1) & mask_bool).sum().item())
                tn += int(((pred_bin == 0) & (y_bin == 0) & mask_bool).sum().item())

            val_loss /= max(1, len(val_set))
            fp_rate = fp / max(1, fp + tn)
            fn_rate = fn / max(1, fn + tp)

        if epoch == 1 or epoch % 5 == 0 or epoch == args.epochs:
            print(f"epoch {epoch:02d} train_loss={avg_loss:.4f} val_loss={val_loss:.4f} "
                  f"FP={fp_rate:.3f} FN={fn_rate:.3f}")

    os.makedirs(os.path.dirname(args.out), exist_ok=True)
    model_cpu = model.to("cpu")
    scripted = torch.jit.script(model_cpu)
    scripted.save(args.out)
    print(f"saved model to {args.out}")


def main():
    parser = argparse.ArgumentParser(description="Train fusion refiner DNN (PyTorch).")
    parser.add_argument("--data", required=True, help="Dataset npz with frames")
    parser.add_argument("--out", required=True, help="Output torchscript path")
    parser.add_argument("--history", type=int, default=3, help="History frames")
    parser.add_argument("--target-window", type=int, default=5, help="Target smoothing window")
    parser.add_argument("--epochs", type=int, default=30, help="Epochs")
    parser.add_argument("--lr", type=float, default=1e-3, help="Learning rate")
    parser.add_argument("--val-split", type=float, default=0.2, help="Validation split")
    parser.add_argument("--patch-size", type=int, default=128, help="Random patch size for training")
    parser.add_argument("--val-samples", type=int, default=50, help="Validation samples per epoch")
    parser.add_argument("--train-samples", type=int, default=200, help="Training samples per epoch")
    parser.add_argument("--device", default="cuda" if torch and torch.cuda.is_available() else "cpu")
    args = parser.parse_args()

    start = time.time()
    train(args)
    print(f"training time: {time.time() - start:.2f}s")


if __name__ == "__main__":
    main()
