#!/usr/bin/env python3
"""Train and compare wave-vs-obstacle classifiers.

Compared methods:
1) PointNet-Lite (ours)
2) PTv3-Tiny baseline (attention baseline inspired by Point Transformer V3, CVPR 2024)
3) Existing z-threshold heuristic baseline from current MASS pipeline
"""

import argparse
import json
from pathlib import Path

import numpy as np
import torch
import torch.nn as nn
import torch.nn.functional as F
from torch.utils.data import DataLoader, TensorDataset


def compute_metrics(y_true: np.ndarray, y_pred: np.ndarray) -> dict:
    y_true = y_true.astype(np.int64)
    y_pred = y_pred.astype(np.int64)

    tp = int(np.sum((y_true == 1) & (y_pred == 1)))
    tn = int(np.sum((y_true == 0) & (y_pred == 0)))
    fp = int(np.sum((y_true == 0) & (y_pred == 1)))
    fn = int(np.sum((y_true == 1) & (y_pred == 0)))

    n = max(1, y_true.size)
    acc = (tp + tn) / n
    prec = tp / max(1, tp + fp)
    rec = tp / max(1, tp + fn)
    f1 = 2.0 * prec * rec / max(1e-9, prec + rec)

    return {
        'accuracy': float(acc),
        'precision': float(prec),
        'recall': float(rec),
        'f1': float(f1),
        'tp': tp,
        'tn': tn,
        'fp': fp,
        'fn': fn,
    }


def split_by_frame(frame_ids: np.ndarray, val_ratio: float, seed: int):
    rng = np.random.default_rng(seed)
    frames = np.unique(frame_ids)
    rng.shuffle(frames)

    n_val = max(1, int(len(frames) * val_ratio))
    val_frames = set(frames[:n_val].tolist())

    val_mask = np.array([fid in val_frames for fid in frame_ids], dtype=bool)
    train_mask = ~val_mask
    return train_mask, val_mask


class PointNetLite(nn.Module):
    def __init__(self, in_dim: int):
        super().__init__()
        self.net = nn.Sequential(
            nn.Linear(in_dim, 64),
            nn.ReLU(),
            nn.Linear(64, 128),
            nn.ReLU(),
            nn.Dropout(0.1),
            nn.Linear(128, 64),
            nn.ReLU(),
            nn.Linear(64, 2),
        )

    def forward(self, x):
        return self.net(x)


class PTv3Tiny(nn.Module):
    """Lightweight attention baseline inspired by Point Transformer V3 (CVPR 2024)."""

    def __init__(self, in_dim: int, d_model: int = 64, nhead: int = 4, layers: int = 2):
        super().__init__()
        self.feat = nn.Linear(in_dim, d_model)
        self.pos = nn.Sequential(
            nn.Linear(3, d_model),
            nn.GELU(),
            nn.Linear(d_model, d_model),
        )
        enc_layer = nn.TransformerEncoderLayer(
            d_model=d_model,
            nhead=nhead,
            dim_feedforward=4 * d_model,
            dropout=0.1,
            activation='gelu',
            batch_first=True,
        )
        self.encoder = nn.TransformerEncoder(enc_layer, num_layers=layers)
        self.cls = nn.Sequential(
            nn.Linear(d_model, d_model),
            nn.GELU(),
            nn.Linear(d_model, 2),
        )

    def forward(self, x):
        h = self.feat(x) + self.pos(x[..., :3])
        h = self.encoder(h)
        return self.cls(h)


class PatchDataset(torch.utils.data.IterableDataset):
    def __init__(self, x, y, frame_ids, patch_size, steps, seed):
        super().__init__()
        self.x = x
        self.y = y
        self.patch_size = patch_size
        self.steps = steps
        self.seed = seed

        self.frame_to_idx = {}
        for i, fid in enumerate(frame_ids.tolist()):
            self.frame_to_idx.setdefault(int(fid), []).append(i)
        self.frames = np.array(sorted(self.frame_to_idx.keys()), dtype=np.int64)

    def __iter__(self):
        worker = torch.utils.data.get_worker_info()
        wid = 0 if worker is None else worker.id
        rng = np.random.default_rng(self.seed + wid)

        for _ in range(self.steps):
            fid = int(self.frames[rng.integers(0, len(self.frames))])
            idxs = np.array(self.frame_to_idx[fid], dtype=np.int64)
            replace = idxs.size < self.patch_size
            sel = rng.choice(idxs, size=self.patch_size, replace=replace)
            yield self.x[sel], self.y[sel]


def train_pointnet(model, train_loader, val_x, val_y, device, epochs, lr, class_weights):
    opt = torch.optim.Adam(model.parameters(), lr=lr)
    criterion = nn.CrossEntropyLoss(weight=class_weights.to(device))
    best_state = None
    best_f1 = -1.0

    for epoch in range(1, epochs + 1):
        model.train()
        for xb, yb in train_loader:
            xb = xb.to(device)
            yb = yb.to(device)
            logits = model(xb)
            loss = criterion(logits, yb)
            opt.zero_grad()
            loss.backward()
            opt.step()

        model.eval()
        with torch.no_grad():
            pred = []
            bs = 4096
            for i in range(0, val_x.shape[0], bs):
                xb = val_x[i:i + bs].to(device)
                logits = model(xb)
                pred.append(torch.argmax(logits, dim=1).cpu().numpy())
            y_pred = np.concatenate(pred)
            m = compute_metrics(val_y.cpu().numpy(), y_pred)

        print(
            f"[PointNet-Lite] epoch={epoch:02d} "
            f"acc={m['accuracy']:.4f} prec={m['precision']:.4f} "
            f"rec={m['recall']:.4f} f1={m['f1']:.4f}"
        )

        if m['f1'] > best_f1:
            best_f1 = m['f1']
            best_state = {k: v.detach().cpu().clone() for k, v in model.state_dict().items()}

    if best_state is not None:
        model.load_state_dict(best_state)

    model.eval()
    with torch.no_grad():
        pred = []
        bs = 4096
        for i in range(0, val_x.shape[0], bs):
            xb = val_x[i:i + bs].to(device)
            logits = model(xb)
            pred.append(torch.argmax(logits, dim=1).cpu().numpy())
        y_pred = np.concatenate(pred)
    return compute_metrics(val_y.cpu().numpy(), y_pred)


def eval_ptv3_full(model, x, y, frame_ids, patch_size, device):
    model.eval()
    y_true_all = []
    y_pred_all = []

    frames = np.unique(frame_ids)
    with torch.no_grad():
        for fid in frames:
            idx = np.flatnonzero(frame_ids == fid)
            if idx.size == 0:
                continue

            for start in range(0, idx.size, patch_size):
                chunk = idx[start:start + patch_size]
                valid_n = chunk.size
                if valid_n < patch_size:
                    pad = np.random.choice(idx, size=patch_size - valid_n, replace=True)
                    chunk = np.concatenate([chunk, pad])

                xb = torch.from_numpy(x[chunk]).unsqueeze(0).to(device)
                logits = model(xb)[0]
                pred = torch.argmax(logits, dim=1).cpu().numpy()[:valid_n]

                y_true_all.append(y[chunk[:valid_n]])
                y_pred_all.append(pred)

    y_true = np.concatenate(y_true_all)
    y_pred = np.concatenate(y_pred_all)
    return compute_metrics(y_true, y_pred)


def train_ptv3(model, x_train, y_train, f_train, x_val, y_val, f_val, device, epochs, lr, patch_size, class_weights):
    dataset = PatchDataset(x_train, y_train, f_train, patch_size=patch_size, steps=220, seed=123)
    loader = DataLoader(dataset, batch_size=16)

    opt = torch.optim.Adam(model.parameters(), lr=lr)
    criterion = nn.CrossEntropyLoss(weight=class_weights.to(device))
    best_state = None
    best_f1 = -1.0

    for epoch in range(1, epochs + 1):
        model.train()
        for xb, yb in loader:
            xb = xb.to(device)
            yb = yb.to(device)
            logits = model(xb)
            loss = criterion(logits.reshape(-1, 2), yb.reshape(-1))
            opt.zero_grad()
            loss.backward()
            opt.step()

        m = eval_ptv3_full(model, x_val, y_val, f_val, patch_size=patch_size, device=device)
        print(
            f"[PTv3-Tiny]   epoch={epoch:02d} "
            f"acc={m['accuracy']:.4f} prec={m['precision']:.4f} "
            f"rec={m['recall']:.4f} f1={m['f1']:.4f}"
        )

        if m['f1'] > best_f1:
            best_f1 = m['f1']
            best_state = {k: v.detach().cpu().clone() for k, v in model.state_dict().items()}

    if best_state is not None:
        model.load_state_dict(best_state)

    return eval_ptv3_full(model, x_val, y_val, f_val, patch_size=patch_size, device=device)


def parse_args():
    p = argparse.ArgumentParser(description='Train and compare obstacle classifiers')
    p.add_argument('--dataset', default='~/vrx_ws/src/mass_perception/data/obstacle_dataset.npz')
    p.add_argument('--out-dir', default='~/vrx_ws/src/mass_perception/models')
    p.add_argument('--epochs', type=int, default=18)
    p.add_argument('--batch-size', type=int, default=4096)
    p.add_argument('--lr', type=float, default=1e-3)
    p.add_argument('--val-ratio', type=float, default=0.2)
    p.add_argument('--seed', type=int, default=42)
    p.add_argument('--z-threshold', type=float, default=1.5)
    p.add_argument('--patch-size', type=int, default=256)
    return p.parse_args()


def main():
    args = parse_args()
    torch.manual_seed(args.seed)
    np.random.seed(args.seed)

    ds_path = Path(args.dataset).expanduser()
    out_dir = Path(args.out_dir).expanduser()
    out_dir.mkdir(parents=True, exist_ok=True)

    data = np.load(ds_path, allow_pickle=True)
    x_raw = data['features'].astype(np.float32)
    y = data['labels'].astype(np.int64)
    frame_ids = data['frame_ids'].astype(np.int32)

    print(f"dataset={ds_path}")
    print(f"samples={x_raw.shape[0]}, features={x_raw.shape[1]}, pos={int(y.sum())}, neg={int((y==0).sum())}")

    train_mask, val_mask = split_by_frame(frame_ids, args.val_ratio, args.seed)
    if train_mask.sum() == 0 or val_mask.sum() == 0:
        raise RuntimeError('Train/val split failed; insufficient frame diversity.')

    x_train_raw = x_raw[train_mask]
    y_train = y[train_mask]
    f_train = frame_ids[train_mask]
    x_val_raw = x_raw[val_mask]
    y_val = y[val_mask]
    f_val = frame_ids[val_mask]

    mean = x_train_raw.mean(axis=0)
    std = x_train_raw.std(axis=0) + 1e-6

    x_train = (x_train_raw - mean) / std
    x_val = (x_val_raw - mean) / std

    device = torch.device('cuda' if torch.cuda.is_available() else 'cpu')
    print(f"device={device}")
    pos_n = int((y_train == 1).sum())
    neg_n = int((y_train == 0).sum())
    w_neg = 0.5 / max(1, neg_n)
    w_pos = 0.5 / max(1, pos_n)
    class_weights = torch.tensor([w_neg, w_pos], dtype=torch.float32)
    print(f"class_weights=[neg={w_neg:.8f}, pos={w_pos:.8f}]")

    # Baseline 0: existing z-threshold heuristic from current MASS pipeline
    y_pred_heur = (x_val_raw[:, 2] > args.z_threshold).astype(np.int64)
    heur_metrics = compute_metrics(y_val, y_pred_heur)
    print(
        f"[z-threshold]  acc={heur_metrics['accuracy']:.4f} prec={heur_metrics['precision']:.4f} "
        f"rec={heur_metrics['recall']:.4f} f1={heur_metrics['f1']:.4f}"
    )

    # Model 1: PointNet-Lite
    train_ds = TensorDataset(
        torch.from_numpy(x_train),
        torch.from_numpy(y_train),
    )
    train_loader = DataLoader(train_ds, batch_size=args.batch_size, shuffle=True, drop_last=False)

    pointnet = PointNetLite(in_dim=x_train.shape[1]).to(device)
    pointnet_metrics = train_pointnet(
        pointnet,
        train_loader,
        torch.from_numpy(x_val),
        torch.from_numpy(y_val),
        device=device,
        epochs=args.epochs,
        lr=args.lr,
        class_weights=class_weights,
    )

    # Model 2: PTv3-Tiny baseline (2024)
    ptv3 = PTv3Tiny(in_dim=x_train.shape[1]).to(device)
    ptv3_metrics = train_ptv3(
        ptv3,
        x_train,
        y_train,
        f_train,
        x_val,
        y_val,
        f_val,
        device=device,
        epochs=max(8, args.epochs // 2),
        lr=args.lr,
        patch_size=args.patch_size,
        class_weights=class_weights,
    )

    # Save artifacts
    torch.save(
        {
            'model_state': pointnet.state_dict(),
            'feature_mean': mean,
            'feature_std': std,
            'feature_names': data['feature_names'],
        },
        out_dir / 'pointnet_lite_obstacle.pt',
    )

    torch.save(
        {
            'model_state': ptv3.state_dict(),
            'feature_mean': mean,
            'feature_std': std,
            'feature_names': data['feature_names'],
        },
        out_dir / 'ptv3_tiny_obstacle.pt',
    )

    results = {
        'dataset': str(ds_path),
        'samples': int(x_raw.shape[0]),
        'train_samples': int(x_train.shape[0]),
        'val_samples': int(x_val.shape[0]),
        'metrics': {
            'z_threshold_baseline': heur_metrics,
            'pointnet_lite': pointnet_metrics,
            'ptv3_tiny_2024_baseline': ptv3_metrics,
        },
        'target_met': pointnet_metrics['accuracy'] >= 0.90,
        'notes': {
            'comparison_algorithm': 'Point Transformer V3 (CVPR 2024) inspired tiny baseline',
            'z_threshold': args.z_threshold,
        },
    }

    out_json = out_dir / 'obstacle_training_results.json'
    out_json.write_text(json.dumps(results, indent=2), encoding='utf-8')

    print('\n=== Final Metrics (validation) ===')
    for k, m in results['metrics'].items():
        print(
            f"{k:28s} acc={m['accuracy']:.4f} "
            f"prec={m['precision']:.4f} rec={m['recall']:.4f} f1={m['f1']:.4f}"
        )

    print(f"\nSaved models to: {out_dir}")
    print(f"Saved metrics to: {out_json}")


if __name__ == '__main__':
    main()
