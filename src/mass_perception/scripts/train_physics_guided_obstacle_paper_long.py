#!/usr/bin/env python3
"""Paper-grade long training with physics-guided curriculum."""

import argparse
import copy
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
ALL_FEATURE_NAMES = BASE_FEATURE_NAMES + PHYS_FEATURE_NAMES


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
    beta2 = 2.0
    f2 = (1.0 + beta2**2) * prec * rec / max(1e-9, beta2**2 * prec + rec)
    return {
        'accuracy': float(acc),
        'precision': float(prec),
        'recall': float(rec),
        'f1': float(f1),
        'f2': float(f2),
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
    radial = np.hypot(x_raw[:, 0], x_raw[:, 1])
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
    radial = np.hypot(x, y)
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
    return x_aug


class PhysicsGuidedNet(nn.Module):
    def __init__(self, geom_dim: int, phys_dim: int, hidden: int = 192):
        super().__init__()
        self.geom = nn.Sequential(
            nn.Linear(geom_dim, hidden),
            nn.LayerNorm(hidden),
            nn.GELU(),
            nn.Linear(hidden, hidden),
            nn.LayerNorm(hidden),
            nn.GELU(),
            nn.Dropout(0.15),
        )
        self.phys = nn.Sequential(
            nn.Linear(phys_dim, hidden),
            nn.LayerNorm(hidden),
            nn.GELU(),
            nn.Linear(hidden, hidden),
            nn.LayerNorm(hidden),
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


class RecallBalancedHybridLoss(nn.Module):
    def __init__(
        self,
        class_weights: torch.Tensor,
        gamma: float = 2.0,
        label_smoothing: float = 0.015,
        ce_weight: float = 0.45,
        focal_weight: float = 0.25,
        tversky_weight: float = 0.30,
        tversky_alpha: float = 0.35,
        tversky_beta: float = 0.65,
        tversky_gamma: float = 1.4,
    ):
        super().__init__()
        self.register_buffer('w', class_weights)
        self.gamma = float(gamma)
        self.label_smoothing = float(label_smoothing)
        self.ce_weight = float(ce_weight)
        self.focal_weight = float(focal_weight)
        self.tversky_weight = float(tversky_weight)
        self.tversky_alpha = float(tversky_alpha)
        self.tversky_beta = float(tversky_beta)
        self.tversky_gamma = float(tversky_gamma)

    def forward(self, logits, target):
        ce_each = F.cross_entropy(
            logits,
            target,
            weight=self.w,
            label_smoothing=self.label_smoothing,
            reduction='none',
        )
        ce = ce_each.mean()

        ce_raw = F.cross_entropy(logits, target, weight=self.w, reduction='none')
        p_true = torch.softmax(logits, dim=1).gather(1, target.unsqueeze(1)).squeeze(1)
        focal = (((1.0 - p_true).clamp(min=1e-6) ** self.gamma) * ce_raw).mean()

        p_occ = torch.softmax(logits, dim=1)[:, 1]
        y_occ = target.float()
        tp = (p_occ * y_occ).sum()
        fp = (p_occ * (1.0 - y_occ)).sum()
        fn = ((1.0 - p_occ) * y_occ).sum()
        tversky = (tp + 1e-6) / (tp + self.tversky_alpha * fp + self.tversky_beta * fn + 1e-6)
        tversky_loss = (1.0 - tversky) ** self.tversky_gamma

        return self.ce_weight * ce + self.focal_weight * focal + self.tversky_weight * tversky_loss


def curriculum_severity(epoch: int, epochs: int):
    t = epoch / max(1, epochs)
    if t <= 0.15:
        return 0.10 + 0.35 * (t / 0.15)
    if t <= 0.75:
        return 0.45 + 0.50 * ((t - 0.15) / 0.60)
    return 0.95 - 0.20 * ((t - 0.75) / 0.25)


def recompute_phys_torch(feat_raw: torch.Tensor):
    x = feat_raw[:, 0]
    y = feat_raw[:, 1]
    z = feat_raw[:, 2]
    radial = torch.sqrt(torch.clamp(x * x + y * y, min=0.0))
    water_band = (z > -1.0) & (z < 2.0)
    if torch.count_nonzero(water_band).item() < 64:
        water_band = torch.ones_like(z, dtype=torch.bool)

    z_ref = z[water_band]
    waterline = torch.median(z_ref)
    mad = torch.median(torch.abs(z_ref - waterline))
    wave_sigma = torch.clamp(1.4826 * mad, min=0.04, max=0.90)

    z_rel = z - waterline
    z_norm = z_rel / (wave_sigma + 1e-3)
    crest_margin = z - (waterline + 2.2 * wave_sigma)
    buoyancy = torch.clamp(z_rel, min=0.0) * torch.exp(-radial / 120.0)
    physics_occ = torch.sigmoid((z_rel - 1.4 * wave_sigma) / (0.22 + 0.55 * wave_sigma))
    wave_like = torch.exp(-0.5 * (z_rel / (1.3 * wave_sigma + 1e-3)) ** 2)

    feat_raw[:, 3] = radial
    feat_raw[:, 4] = torch.abs(z)
    feat_raw[:, 5] = torch.atan2(y, x)
    feat_raw[:, 6] = z_rel
    feat_raw[:, 7] = z_norm
    feat_raw[:, 8] = crest_margin
    feat_raw[:, 9] = buoyancy
    feat_raw[:, 10] = physics_occ
    feat_raw[:, 11] = wave_like
    return feat_raw


def augment_batch_raw(feat_raw: torch.Tensor, severity: float, std: torch.Tensor):
    if severity <= 1e-6:
        return feat_raw

    out = feat_raw.clone()
    xy_std = 0.01 + 0.11 * severity
    z_std = 0.02 + 0.30 * severity
    out[:, 0] += torch.randn_like(out[:, 0]) * xy_std
    out[:, 1] += torch.randn_like(out[:, 1]) * xy_std
    out[:, 2] += torch.randn_like(out[:, 2]) * z_std

    p_drop_feat = min(0.18, 0.02 + 0.14 * severity)
    drop_mask = torch.rand_like(out[:, 3:]) < p_drop_feat
    out[:, 3:] = torch.where(drop_mask, torch.zeros_like(out[:, 3:]), out[:, 3:])

    p_sparse = min(0.22, 0.03 + 0.18 * severity)
    sparse_mask = torch.rand(out.shape[0], device=out.device) < p_sparse
    if torch.count_nonzero(sparse_mask).item() > 0:
        out[sparse_mask, 2] = out[sparse_mask, 2] - torch.abs(torch.randn_like(out[sparse_mask, 2])) * (0.15 + 0.25 * severity)

    out = recompute_phys_torch(out)
    out = torch.nan_to_num(out, nan=0.0, posinf=3.0, neginf=-3.0)
    # clamp by training std to keep stable tails
    clamp_ref = 8.0 * torch.clamp(std, min=1e-6)
    out = torch.max(torch.min(out, clamp_ref), -clamp_ref)
    return out


@torch.no_grad()
def update_ema(ema_model: nn.Module, model: nn.Module, decay: float):
    for p_ema, p in zip(ema_model.parameters(), model.parameters()):
        p_ema.mul_(decay).add_(p.data, alpha=1.0 - decay)
    for b_ema, b in zip(ema_model.buffers(), model.buffers()):
        b_ema.copy_(b)


def evaluate(model, x_raw, y, mean_t, std_t, device, geom_dim, batch_size=8192):
    model.eval()
    pred = []
    with torch.no_grad():
        for i in range(0, x_raw.shape[0], batch_size):
            xb = x_raw[i:i + batch_size].to(device)
            xb = (xb - mean_t) / std_t
            logits = model(xb[:, :geom_dim], xb[:, geom_dim:])
            pred.append(torch.argmax(logits, dim=1).cpu().numpy())
    y_pred = np.concatenate(pred)
    return compute_metrics(y.cpu().numpy(), y_pred)


def parse_args():
    ap = argparse.ArgumentParser(description='Paper-grade long training')
    ap.add_argument('--dataset', default='~/vrx_ws/src/mass_perception/data/obstacle_dataset_dynamic_dense.npz')
    ap.add_argument('--out-dir', default='~/vrx_ws/src/mass_perception/models_physics_paper_long')
    ap.add_argument('--epochs', type=int, default=320)
    ap.add_argument('--batch-size', type=int, default=3072)
    ap.add_argument('--lr', type=float, default=9e-4)
    ap.add_argument('--weight-decay', type=float, default=1.2e-4)
    ap.add_argument('--val-ratio', type=float, default=0.2)
    ap.add_argument('--seed', type=int, default=42)
    ap.add_argument('--z-threshold', type=float, default=1.5)
    ap.add_argument('--focal-gamma', type=float, default=2.0)
    ap.add_argument('--label-smoothing', type=float, default=0.015)
    ap.add_argument('--ce-weight', type=float, default=0.45)
    ap.add_argument('--focal-weight', type=float, default=0.25)
    ap.add_argument('--tversky-weight', type=float, default=0.30)
    ap.add_argument('--tversky-alpha', type=float, default=0.35)
    ap.add_argument('--tversky-beta', type=float, default=0.65)
    ap.add_argument('--tversky-gamma', type=float, default=1.4)
    ap.add_argument('--pos-weight-scale', type=float, default=1.10)
    ap.add_argument('--severity-floor', type=float, default=0.0)
    ap.add_argument('--severity-ceil', type=float, default=1.0)
    ap.add_argument('--consistency-base', type=float, default=0.04)
    ap.add_argument('--consistency-scale', type=float, default=0.10)
    ap.add_argument('--init-ckpt', default='')
    ap.add_argument('--amp', action='store_true')
    ap.add_argument('--save-every', type=int, default=25)
    return ap.parse_args()


def main():
    args = parse_args()
    torch.manual_seed(args.seed)
    np.random.seed(args.seed)

    ds_path = Path(args.dataset).expanduser()
    out_dir = Path(args.out_dir).expanduser()
    out_dir.mkdir(parents=True, exist_ok=True)
    ckpt_dir = out_dir / 'checkpoints'
    ckpt_dir.mkdir(parents=True, exist_ok=True)

    data = np.load(ds_path, allow_pickle=True)
    x_raw = data['features'].astype(np.float32)
    y = data['labels'].astype(np.int64)
    frame_ids = data['frame_ids'].astype(np.int32)
    x_aug = build_augmented_features(x_raw, frame_ids)

    print(f'dataset={ds_path}')
    print(
        f'samples={x_aug.shape[0]}, features={x_aug.shape[1]}, '
        f'pos={int(y.sum())}, neg={int((y==0).sum())}'
    )

    train_mask, val_mask = split_by_frame(frame_ids, args.val_ratio, args.seed)
    x_train_raw = x_aug[train_mask]
    y_train = y[train_mask]
    x_val_raw = x_aug[val_mask]
    y_val = y[val_mask]

    mean = x_train_raw.mean(axis=0).astype(np.float32)
    std = (x_train_raw.std(axis=0) + 1e-6).astype(np.float32)
    device = torch.device('cuda' if torch.cuda.is_available() else 'cpu')
    print(f'device={device}')

    total = max(1, int(y_train.shape[0]))
    pos_n = int((y_train == 1).sum())
    neg_n = int((y_train == 0).sum())
    w_neg = total / max(1.0, 2.0 * neg_n)
    w_pos = total / max(1.0, 2.0 * pos_n)
    w_pos *= float(args.pos_weight_scale)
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
    if args.init_ckpt:
        init_path = Path(args.init_ckpt).expanduser()
        if init_path.exists():
            init_obj = torch.load(str(init_path), map_location='cpu')
            init_state = init_obj['model_state'] if isinstance(init_obj, dict) and 'model_state' in init_obj else init_obj
            load_ret = model.load_state_dict(init_state, strict=False)
            print(
                f'init_ckpt={init_path}, '
                f'missing={len(load_ret.missing_keys)}, unexpected={len(load_ret.unexpected_keys)}'
            )
        else:
            print(f'init_ckpt_not_found={init_path}, training_from_scratch=True')
    ema_model = copy.deepcopy(model).to(device).eval()
    for p in ema_model.parameters():
        p.requires_grad_(False)

    optimizer = torch.optim.AdamW(model.parameters(), lr=args.lr, weight_decay=args.weight_decay)
    train_ds = TensorDataset(torch.from_numpy(x_train_raw), torch.from_numpy(y_train))
    train_loader = DataLoader(train_ds, batch_size=args.batch_size, shuffle=True, drop_last=False, pin_memory=True)
    criterion = RecallBalancedHybridLoss(
        class_weights=class_weights,
        gamma=args.focal_gamma,
        label_smoothing=args.label_smoothing,
        ce_weight=args.ce_weight,
        focal_weight=args.focal_weight,
        tversky_weight=args.tversky_weight,
        tversky_alpha=args.tversky_alpha,
        tversky_beta=args.tversky_beta,
        tversky_gamma=args.tversky_gamma,
    )
    scaler = torch.amp.GradScaler(device='cuda', enabled=args.amp and device.type == 'cuda')
    scheduler = torch.optim.lr_scheduler.OneCycleLR(
        optimizer,
        max_lr=args.lr,
        epochs=args.epochs,
        steps_per_epoch=max(1, len(train_loader)),
        pct_start=0.12,
        div_factor=10.0,
        final_div_factor=35.0,
    )

    mean_t = torch.from_numpy(mean).to(device)
    std_t = torch.from_numpy(std).to(device)
    y_val_t = torch.from_numpy(y_val)
    x_val_raw_t = torch.from_numpy(x_val_raw.astype(np.float32))

    best_f1 = -1.0
    best_f2 = -1.0
    best_state = None
    history = []

    for epoch in range(1, args.epochs + 1):
        model.train()
        sev = float(curriculum_severity(epoch, args.epochs))
        sev = float(np.clip(sev, args.severity_floor, args.severity_ceil))
        losses = []

        for xb_raw, yb in train_loader:
            xb_raw = xb_raw.to(device, non_blocking=True)
            yb = yb.to(device, non_blocking=True)
            xb_aug = augment_batch_raw(xb_raw, sev, std_t)
            xb = (xb_aug - mean_t) / std_t

            optimizer.zero_grad(set_to_none=True)
            with torch.amp.autocast(device_type='cuda', enabled=args.amp and device.type == 'cuda'):
                logits = model(xb[:, :geom_dim], xb[:, geom_dim:])
                main_loss = criterion(logits, yb)
                p_pred = torch.softmax(logits, dim=1)[:, 1]
                p_phys = torch.clamp(xb_aug[:, 10], 0.0, 1.0).detach()
                cons_w = float(args.consistency_base + args.consistency_scale * sev)
                cons_loss = F.smooth_l1_loss(p_pred, p_phys)
                loss = main_loss + cons_w * cons_loss

            scaler.scale(loss).backward()
            scaler.unscale_(optimizer)
            nn.utils.clip_grad_norm_(model.parameters(), max_norm=4.0)
            scaler.step(optimizer)
            scaler.update()
            scheduler.step()
            update_ema(ema_model, model, decay=0.9985)
            losses.append(float(loss.item()))

        m = evaluate(ema_model, x_val_raw_t, y_val_t, mean_t, std_t, device=device, geom_dim=geom_dim)
        lr_cur = float(optimizer.param_groups[0]['lr'])
        loss_avg = float(np.mean(losses)) if losses else 0.0
        history.append({'epoch': epoch, 'severity': sev, 'train_loss': loss_avg, 'lr': lr_cur, **m})
        print(
            f"[PaperLong] epoch={epoch:03d} sev={sev:.3f} lr={lr_cur:.8f} loss={loss_avg:.5f} "
            f"acc={m['accuracy']:.4f} prec={m['precision']:.4f} rec={m['recall']:.4f} "
            f"f1={m['f1']:.4f} f2={m['f2']:.4f}"
        )

        if (m['f2'] > best_f2 + 1e-8) or (abs(m['f2'] - best_f2) <= 1e-8 and m['f1'] > best_f1):
            best_f1 = m['f1']
            best_f2 = m['f2']
            best_state = {k: v.detach().cpu().clone() for k, v in ema_model.state_dict().items()}
            torch.save(
                {
                    'model_state': best_state,
                    'feature_mean': mean,
                    'feature_std': std,
                    'feature_names': np.asarray(ALL_FEATURE_NAMES, dtype=object),
                    'model_type': 'physics_guided_net',
                    'geom_dim': geom_dim,
                    'phys_dim': phys_dim,
                    'training_cfg': vars(args),
                    'best_f1': best_f1,
                    'best_f2': best_f2,
                },
                out_dir / 'physics_guided_obstacle_best.pt',
            )

        if epoch % args.save_every == 0:
            torch.save(
                {
                    'model_state': ema_model.state_dict(),
                    'feature_mean': mean,
                    'feature_std': std,
                    'feature_names': np.asarray(ALL_FEATURE_NAMES, dtype=object),
                    'model_type': 'physics_guided_net',
                    'geom_dim': geom_dim,
                    'phys_dim': phys_dim,
                    'training_cfg': vars(args),
                    'epoch': epoch,
                    'val_metrics': m,
                },
                ckpt_dir / f'epoch_{epoch:03d}.pt',
            )

    if best_state is None:
        best_state = {k: v.detach().cpu().clone() for k, v in ema_model.state_dict().items()}
    ema_model.load_state_dict(best_state)
    final = evaluate(ema_model, x_val_raw_t, y_val_t, mean_t, std_t, device=device, geom_dim=geom_dim)

    final_ckpt = out_dir / 'physics_guided_obstacle_paper_long.pt'
    torch.save(
        {
            'model_state': ema_model.state_dict(),
            'feature_mean': mean,
            'feature_std': std,
            'feature_names': np.asarray(ALL_FEATURE_NAMES, dtype=object),
            'model_type': 'physics_guided_net',
            'geom_dim': geom_dim,
            'phys_dim': phys_dim,
            'training_cfg': vars(args),
            'best_f1': best_f1,
            'best_f2': best_f2,
        },
        final_ckpt,
    )

    out_json = out_dir / 'paper_long_training_results.json'
    out = {
        'dataset': str(ds_path),
        'samples': int(x_aug.shape[0]),
        'train_samples': int(x_train_raw.shape[0]),
        'val_samples': int(x_val_raw.shape[0]),
        'metrics': {
            'z_threshold_baseline': heur,
            'paper_long_physics_guided': final,
        },
        'best_f1': float(best_f1),
        'best_f2': float(best_f2),
        'target_met': final['accuracy'] >= 0.90,
        'checkpoint': str(final_ckpt),
        'history_last': history[-1] if history else {},
    }
    out_json.write_text(json.dumps(out, indent=2), encoding='utf-8')

    print('\n=== Paper Long Final Metrics ===')
    print(
        f"paper_long_physics_guided acc={final['accuracy']:.4f} "
        f"prec={final['precision']:.4f} rec={final['recall']:.4f} "
        f"f1={final['f1']:.4f} f2={final['f2']:.4f}"
    )
    print(f'Saved checkpoint: {final_ckpt}')
    print(f'Saved metrics: {out_json}')


if __name__ == '__main__':
    main()
