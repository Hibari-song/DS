#!/usr/bin/env python3
"""Long-run physics-guided training for wave-vs-obstacle classification."""

import argparse
import json
from pathlib import Path

import numpy as np
import torch
import torch.nn as nn
import torch.nn.functional as F
from torch.utils.data import DataLoader, TensorDataset


BASE_FEATURE_NAMES = ['x', 'y', 'z', 'radial', 'abs_z', 'azimuth']
PHYS_FEATURE_NAMES = [
    'z_rel_water',
    'z_norm_wave',
    'crest_margin',
    'buoyancy_proxy',
    'physics_occ_prob',
    'wave_likelihood',
]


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
    return ~val_mask, val_mask


def _sigmoid_np(x):
    return 1.0 / (1.0 + np.exp(-x))


def _wave_stats_per_frame(x_raw: np.ndarray, frame_ids: np.ndarray):
    z = x_raw[:, 2]
    radial = x_raw[:, 3] if x_raw.shape[1] > 3 else np.hypot(x_raw[:, 0], x_raw[:, 1])
    waterline = np.zeros_like(z, dtype=np.float32)
    wave_sigma = np.zeros_like(z, dtype=np.float32)

    for fid in np.unique(frame_ids):
        idx = np.flatnonzero(frame_ids == fid)
        if idx.size == 0:
            continue
        zf = z[idx]
        rf = radial[idx]
        near = rf < 120.0
        water_band = (zf > -1.0) & (zf < 2.0)
        mask = near & water_band
        if np.count_nonzero(mask) < 80:
            mask = water_band
        if np.count_nonzero(mask) < 50:
            mask = np.ones_like(zf, dtype=bool)

        z_ref = zf[mask]
        wl = float(np.median(z_ref))
        mad = float(np.median(np.abs(z_ref - wl)))
        ws = float(np.clip(1.4826 * mad, 0.04, 0.90))

        waterline[idx] = wl
        wave_sigma[idx] = ws

    return waterline, wave_sigma


def build_augmented_features(x_raw: np.ndarray, frame_ids: np.ndarray):
    x = x_raw[:, 0]
    y = x_raw[:, 1]
    z = x_raw[:, 2]
    radial = x_raw[:, 3] if x_raw.shape[1] > 3 else np.hypot(x, y)
    waterline, wave_sigma = _wave_stats_per_frame(x_raw, frame_ids)

    z_rel = z - waterline
    z_norm = z_rel / (wave_sigma + 1e-3)
    crest_margin = z - (waterline + 2.2 * wave_sigma)
    buoyancy = np.maximum(0.0, z_rel) * np.exp(-radial / 120.0)
    physics_occ = _sigmoid_np((z_rel - 1.4 * wave_sigma) / (0.22 + 0.55 * wave_sigma))
    wave_like = np.exp(-0.5 * (z_rel / (1.3 * wave_sigma + 1e-3)) ** 2)

    phys = np.column_stack([
        z_rel,
        z_norm,
        crest_margin,
        buoyancy,
        physics_occ,
        wave_like,
    ]).astype(np.float32)

    x_aug = np.column_stack([x_raw.astype(np.float32), phys]).astype(np.float32)
    names = BASE_FEATURE_NAMES + PHYS_FEATURE_NAMES
    return x_aug, names


class PhysicsGuidedNet(nn.Module):
    def __init__(self, geom_dim: int, phys_dim: int, hidden: int = 128):
        super().__init__()
        self.geom = nn.Sequential(
            nn.Linear(geom_dim, hidden),
            nn.GELU(),
            nn.Linear(hidden, hidden),
            nn.GELU(),
            nn.Dropout(0.15),
        )
        self.phys = nn.Sequential(
            nn.Linear(phys_dim, hidden),
            nn.GELU(),
            nn.Linear(hidden, hidden),
            nn.GELU(),
            nn.Dropout(0.15),
        )
        self.gate = nn.Sequential(
            nn.Linear(hidden * 2, hidden),
            nn.GELU(),
            nn.Linear(hidden, hidden),
            nn.Sigmoid(),
        )
        self.cls = nn.Sequential(
            nn.Linear(hidden * 3, hidden),
            nn.GELU(),
            nn.Dropout(0.10),
            nn.Linear(hidden, 2),
        )

    def forward(self, x_geom, x_phys):
        hg = self.geom(x_geom)
        hp = self.phys(x_phys)
        g = self.gate(torch.cat([hg, hp], dim=1))
        fused = g * hg + (1.0 - g) * hp
        return self.cls(torch.cat([hg, hp, fused], dim=1))


class WeightedFocalLoss(nn.Module):
    def __init__(self, class_weights: torch.Tensor, gamma: float = 2.0):
        super().__init__()
        self.register_buffer('w', class_weights)
        self.gamma = float(gamma)

    def forward(self, logits, target):
        ce_each = F.cross_entropy(logits, target, weight=self.w, reduction='none')
        ce = ce_each.mean()
        pt = torch.exp(-ce_each)
        focal = (((1.0 - pt) ** self.gamma) * ce_each).mean()
        return 0.5 * ce + 0.5 * focal


def evaluate(model, x_val, y_val, device, geom_dim, batch=8192):
    model.eval()
    pred = []
    with torch.no_grad():
        for i in range(0, x_val.shape[0], batch):
            xb = x_val[i:i + batch].to(device)
            logits = model(xb[:, :geom_dim], xb[:, geom_dim:])
            pred.append(torch.argmax(logits, dim=1).cpu().numpy())
    y_pred = np.concatenate(pred)
    return compute_metrics(y_val.cpu().numpy(), y_pred)


def parse_args():
    ap = argparse.ArgumentParser(description='Long-run physics-guided obstacle training')
    ap.add_argument('--dataset', default='~/vrx_ws/src/mass_perception/data/obstacle_dataset_dynamic_dense.npz')
    ap.add_argument('--out-dir', default='~/vrx_ws/src/mass_perception/models_physics_long')
    ap.add_argument('--epochs', type=int, default=120)
    ap.add_argument('--batch-size', type=int, default=4096)
    ap.add_argument('--lr', type=float, default=8e-4)
    ap.add_argument('--weight-decay', type=float, default=1e-4)
    ap.add_argument('--val-ratio', type=float, default=0.2)
    ap.add_argument('--seed', type=int, default=42)
    ap.add_argument('--z-threshold', type=float, default=1.5)
    ap.add_argument('--focal-gamma', type=float, default=2.0)
    ap.add_argument('--amp', action='store_true')
    return ap.parse_args()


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

    x_aug, feature_names = build_augmented_features(x_raw, frame_ids)

    print(f'dataset={ds_path}')
    print(
        f'samples={x_aug.shape[0]}, features={x_aug.shape[1]}, '
        f'pos={int(y.sum())}, neg={int((y==0).sum())}'
    )

    train_mask, val_mask = split_by_frame(frame_ids, args.val_ratio, args.seed)
    if train_mask.sum() == 0 or val_mask.sum() == 0:
        raise RuntimeError('Train/val split failed; insufficient frame diversity.')

    x_train_raw = x_aug[train_mask]
    y_train = y[train_mask]
    x_val_raw = x_aug[val_mask]
    y_val = y[val_mask]

    mean = x_train_raw.mean(axis=0)
    std = x_train_raw.std(axis=0) + 1e-6

    x_train = ((x_train_raw - mean) / std).astype(np.float32)
    x_val = ((x_val_raw - mean) / std).astype(np.float32)

    device = torch.device('cuda' if torch.cuda.is_available() else 'cpu')
    print(f'device={device}')
    pos_n = int((y_train == 1).sum())
    neg_n = int((y_train == 0).sum())
    total = max(1, pos_n + neg_n)
    w_neg = total / max(1.0, 2.0 * neg_n)
    w_pos = total / max(1.0, 2.0 * pos_n)
    class_weights = torch.tensor([w_neg, w_pos], dtype=torch.float32, device=device)
    print(f'class_weights=[neg={w_neg:.8f}, pos={w_pos:.8f}]')

    y_pred_heur = (x_val_raw[:, 2] > args.z_threshold).astype(np.int64)
    heur = compute_metrics(y_val, y_pred_heur)
    print(
        f"[z-threshold] acc={heur['accuracy']:.4f} prec={heur['precision']:.4f} "
        f"rec={heur['recall']:.4f} f1={heur['f1']:.4f}"
    )

    geom_dim = len(BASE_FEATURE_NAMES)
    phys_dim = len(PHYS_FEATURE_NAMES)

    model = PhysicsGuidedNet(geom_dim=geom_dim, phys_dim=phys_dim).to(device)
    optimizer = torch.optim.AdamW(model.parameters(), lr=args.lr, weight_decay=args.weight_decay)
    scheduler = torch.optim.lr_scheduler.CosineAnnealingLR(
        optimizer,
        T_max=max(10, args.epochs),
        eta_min=args.lr * 0.05,
    )
    criterion = WeightedFocalLoss(class_weights=class_weights, gamma=args.focal_gamma)
    scaler = torch.cuda.amp.GradScaler(enabled=args.amp and device.type == 'cuda')

    train_ds = TensorDataset(torch.from_numpy(x_train), torch.from_numpy(y_train))
    train_loader = DataLoader(train_ds, batch_size=args.batch_size, shuffle=True, drop_last=False)

    x_val_t = torch.from_numpy(x_val)
    y_val_t = torch.from_numpy(y_val)

    best_f1 = -1.0
    best_state = None
    history = []

    for epoch in range(1, args.epochs + 1):
        model.train()
        losses = []
        for xb, yb in train_loader:
            xb = xb.to(device)
            yb = yb.to(device)
            optimizer.zero_grad(set_to_none=True)
            with torch.cuda.amp.autocast(enabled=args.amp and device.type == 'cuda'):
                logits = model(xb[:, :geom_dim], xb[:, geom_dim:])
                loss = criterion(logits, yb)
            scaler.scale(loss).backward()
            scaler.unscale_(optimizer)
            nn.utils.clip_grad_norm_(model.parameters(), max_norm=4.0)
            scaler.step(optimizer)
            scaler.update()
            losses.append(float(loss.item()))

        scheduler.step()
        m = evaluate(model, x_val_t, y_val_t, device=device, geom_dim=geom_dim)
        lr_cur = float(optimizer.param_groups[0]['lr'])
        loss_avg = float(np.mean(losses)) if losses else 0.0
        history.append({'epoch': epoch, 'train_loss': loss_avg, 'lr': lr_cur, **m})

        print(
            f"[PhysicsGuided] epoch={epoch:03d} lr={lr_cur:.7f} loss={loss_avg:.5f} "
            f"acc={m['accuracy']:.4f} prec={m['precision']:.4f} rec={m['recall']:.4f} f1={m['f1']:.4f}"
        )

        if m['f1'] > best_f1:
            best_f1 = m['f1']
            best_state = {k: v.detach().cpu().clone() for k, v in model.state_dict().items()}

    if best_state is None:
        best_state = {k: v.detach().cpu().clone() for k, v in model.state_dict().items()}
    model.load_state_dict(best_state)
    final = evaluate(model, x_val_t, y_val_t, device=device, geom_dim=geom_dim)

    ckpt_path = out_dir / 'physics_guided_obstacle.pt'
    torch.save(
        {
            'model_state': model.state_dict(),
            'feature_mean': mean.astype(np.float32),
            'feature_std': std.astype(np.float32),
            'feature_names': np.asarray(feature_names, dtype=object),
            'model_type': 'physics_guided_net',
            'geom_dim': geom_dim,
            'phys_dim': phys_dim,
            'training_cfg': vars(args),
        },
        ckpt_path,
    )

    result = {
        'dataset': str(ds_path),
        'samples': int(x_aug.shape[0]),
        'train_samples': int(x_train.shape[0]),
        'val_samples': int(x_val.shape[0]),
        'model': 'physics_guided_net',
        'metrics': {
            'z_threshold_baseline': heur,
            'physics_guided_long_train': final,
        },
        'history_last_epoch': history[-1] if history else {},
        'best_f1': float(best_f1),
        'target_met': final['accuracy'] >= 0.90,
        'feature_names': feature_names,
        'checkpoint': str(ckpt_path),
    }

    out_json = out_dir / 'physics_guided_training_results.json'
    out_json.write_text(json.dumps(result, indent=2), encoding='utf-8')

    print('\n=== Long Training Final Metrics ===')
    print(
        f"physics_guided_long_train acc={final['accuracy']:.4f} "
        f"prec={final['precision']:.4f} rec={final['recall']:.4f} f1={final['f1']:.4f}"
    )
    print(f'Saved checkpoint: {ckpt_path}')
    print(f'Saved metrics: {out_json}')


if __name__ == '__main__':
    main()
