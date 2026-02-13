#!/usr/bin/env python3
"""Adaptive evidence-grid fusion evaluation in VRX.

Compares:
1) Baseline grid from z-threshold heuristic
2) Adaptive D-S evidence fusion grid (heuristic + DL)

Reports misclassification rate and false alarm rate online.
"""

import argparse
import heapq
import json
import math
import time
from pathlib import Path

import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import PointCloud2
from sensor_msgs_py import point_cloud2 as pc2
from std_msgs.msg import Float32MultiArray
import torch
import torch.nn as nn


OBSTACLES_WORLD = [
    {"name": "mass_obs_buoy_1", "x": -460.0, "y": 240.0, "radius": 8.0},
    {"name": "mass_obs_buoy_2", "x": -640.0, "y": 210.0, "radius": 8.0},
    {"name": "mass_obs_buoy_3", "x": -470.0, "y": 55.0, "radius": 8.0},
    {"name": "mass_obs_buoy_4", "x": -690.0, "y": 95.0, "radius": 8.0},
    {"name": "mass_obs_boat_1", "x": -410.0, "y": 145.0, "radius": 12.0},
    {"name": "mass_obs_boat_2", "x": -585.0, "y": 28.0, "radius": 12.0},
    {"name": "mass_obs_boat_3", "x": -705.0, "y": 185.0, "radius": 12.0},
    {"name": "mass_obs_dock_1", "x": -520.0, "y": 330.0, "radius": 24.0},
    {"name": "mass_obs_dock_2", "x": -680.0, "y": 270.0, "radius": 24.0},
]


def _sigmoid_np(x):
    return 1.0 / (1.0 + np.exp(-x))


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


class PhysicsGuidedNet(nn.Module):
    def __init__(self, geom_dim: int, phys_dim: int, hidden: int = 128, use_layernorm: bool = False):
        super().__init__()
        if use_layernorm:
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
        else:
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


def confusion_update(cm: np.ndarray, y_true: np.ndarray, y_pred: np.ndarray):
    cm[0] += int(np.sum((y_true == 1) & (y_pred == 1)))  # TP
    cm[1] += int(np.sum((y_true == 0) & (y_pred == 0)))  # TN
    cm[2] += int(np.sum((y_true == 0) & (y_pred == 1)))  # FP
    cm[3] += int(np.sum((y_true == 1) & (y_pred == 0)))  # FN


def metrics_from_confusion(cm: np.ndarray) -> dict:
    tp, tn, fp, fn = [int(x) for x in cm.tolist()]
    n = max(1, tp + tn + fp + fn)
    mis = (fp + fn) / n
    far = fp / max(1, fp + tn)
    rec = tp / max(1, tp + fn)
    prec = tp / max(1, tp + fp)
    return {
        'misclassification_rate': float(mis),
        'false_alarm_rate': float(far),
        'recall': float(rec),
        'precision': float(prec),
        'tp': tp,
        'tn': tn,
        'fp': fp,
        'fn': fn,
    }


class SafePathPlanner:
    DIRECTIONS = [
        (-1, 0, 1.0), (1, 0, 1.0), (0, -1, 1.0), (0, 1, 1.0),
        (-1, -1, 1.414), (-1, 1, 1.414), (1, -1, 1.414), (1, 1, 1.414),
    ]

    @staticmethod
    def plan(occ_grid, unk_grid, start, goal, impassable_threshold, unknown_cost_factor, occupied_cost_factor):
        rows, cols = occ_grid.shape
        sr, sc = int(np.clip(start[0], 0, rows - 1)), int(np.clip(start[1], 0, cols - 1))
        gr, gc = int(np.clip(goal[0], 0, rows - 1)), int(np.clip(goal[1], 0, cols - 1))

        if occ_grid[gr, gc] >= impassable_threshold:
            best = None
            best_dist = 1e9
            for r in range(max(0, gr - 8), min(rows, gr + 9)):
                for c in range(max(0, gc - 8), min(cols, gc + 9)):
                    if occ_grid[r, c] < impassable_threshold:
                        d = abs(r - gr) + abs(c - gc)
                        if d < best_dist:
                            best_dist = d
                            best = (r, c)
            if best is None:
                return [], float('inf')
            gr, gc = best

        open_set = [(0.0, sr, sc)]
        g_cost = np.full((rows, cols), np.inf, dtype=np.float32)
        g_cost[sr, sc] = 0.0
        came_from = {}
        closed = np.zeros((rows, cols), dtype=bool)

        def h(r, c):
            return math.hypot(float(r - gr), float(c - gc))

        while open_set:
            _, cr, cc = heapq.heappop(open_set)
            if closed[cr, cc]:
                continue
            if cr == gr and cc == gc:
                path = [(gr, gc)]
                cur = (gr, gc)
                while cur in came_from:
                    cur = came_from[cur]
                    path.append(cur)
                path.reverse()
                return path, float(g_cost[gr, gc])

            closed[cr, cc] = True
            for dr, dc, move_cost in SafePathPlanner.DIRECTIONS:
                nr, nc = cr + dr, cc + dc
                if nr < 0 or nr >= rows or nc < 0 or nc >= cols:
                    continue
                if closed[nr, nc]:
                    continue
                if occ_grid[nr, nc] >= impassable_threshold:
                    continue
                cell_cost = (
                    move_cost
                    + occupied_cost_factor * float(occ_grid[nr, nc])
                    + unknown_cost_factor * float(unk_grid[nr, nc])
                )
                ng = float(g_cost[cr, cc]) + cell_cost
                if ng < float(g_cost[nr, nc]):
                    g_cost[nr, nc] = ng
                    came_from[(nr, nc)] = (cr, cc)
                    heapq.heappush(open_set, (ng + h(nr, nc), nr, nc))

        return [], float('inf')


class AdaptiveEvidenceGridEval(Node):
    def __init__(self, args):
        super().__init__('adaptive_evidence_grid_eval')
        self.args = args

        self.grid_range = float(args.grid_range)
        self.res = float(args.grid_resolution)
        self.grid_w = int(round(2.0 * self.grid_range / self.res))
        self.grid_h = self.grid_w

        self.x_min = -self.grid_range
        self.y_min = -self.grid_range

        self.temporal_alpha = float(args.temporal_alpha)
        self.prev_fused = np.full((self.grid_h, self.grid_w), 0.5, dtype=np.float32)
        # Temporal evidence memory grid (D-S masses).
        self.mem_mo = np.zeros((self.grid_h, self.grid_w), dtype=np.float32)
        self.mem_mf = np.zeros((self.grid_h, self.grid_w), dtype=np.float32)
        self.mem_mu = np.ones((self.grid_h, self.grid_w), dtype=np.float32)
        self.mem_occ_state = np.zeros((self.grid_h, self.grid_w), dtype=bool)

        self.total_yaw = args.wamv_yaw + args.sensor_yaw_offset
        self.cy = math.cos(self.total_yaw)
        self.sy = math.sin(self.total_yaw)
        self.rng = np.random.default_rng(int(args.sim_seed))

        self.dynamic_obs_world = []

        self.cm_baseline = np.zeros(4, dtype=np.int64)
        self.cm_fusion = np.zeros(4, dtype=np.int64)
        self.cm_camera = np.zeros(4, dtype=np.int64)
        self.cm_other = np.zeros(4, dtype=np.int64)
        self.frames = 0
        self.eval_frames = 0
        self.evaluate_path_safety = bool(args.evaluate_path_safety)
        self.start_cell = (
            int(np.clip(math.floor((0.0 - self.y_min) / self.res), 0, self.grid_h - 1)),
            int(np.clip(math.floor((0.0 - self.x_min) / self.res), 0, self.grid_w - 1)),
        )
        self.goal_cells = self._parse_goal_cells(args.goal_set)
        self.path_stats = {
            'baseline': self._new_path_stats(),
            'camera_only': self._new_path_stats(),
            'other_sensor_only': self._new_path_stats(),
            'adaptive_fusion': self._new_path_stats(),
        }

        self.use_dl = False
        self.model = None
        self.mean = None
        self.std = None
        self.feature_names = ['x', 'y', 'z', 'radial', 'abs_z', 'azimuth']
        self.model_type = 'pointnet_lite'
        self.geom_dim = len(self.feature_names)
        self.phys_dim = 0
        self.last_wave_sigma = 0.20
        if args.model and Path(args.model).expanduser().exists():
            ckpt = torch.load(str(Path(args.model).expanduser()), map_location='cpu')
            self.mean = np.asarray(ckpt['feature_mean'], dtype=np.float32)
            self.std = np.asarray(ckpt['feature_std'], dtype=np.float32)
            if 'feature_names' in ckpt:
                self.feature_names = [str(x) for x in ckpt['feature_names']]
            self.model_type = str(ckpt.get('model_type', 'pointnet_lite'))

            if self.model_type == 'physics_guided_net':
                self.geom_dim = int(ckpt.get('geom_dim', 6))
                self.phys_dim = int(ckpt.get('phys_dim', max(0, self.mean.shape[0] - self.geom_dim)))
                model_state = ckpt['model_state']
                hidden = int(model_state['geom.0.weight'].shape[0])
                use_layernorm = ('geom.1.weight' in model_state) and ('phys.1.weight' in model_state)
                self.model = PhysicsGuidedNet(
                    geom_dim=self.geom_dim,
                    phys_dim=self.phys_dim,
                    hidden=hidden,
                    use_layernorm=use_layernorm,
                )
            else:
                self.geom_dim = int(self.mean.shape[0])
                self.phys_dim = 0
                self.model = PointNetLite(in_dim=self.mean.shape[0])
            self.model.load_state_dict(ckpt['model_state'])
            self.device = torch.device('cuda' if torch.cuda.is_available() else 'cpu')
            self.model.to(self.device)
            self.model.eval()
            self.use_dl = True
        else:
            self.device = torch.device('cpu')

        self.pub_fused = self.create_publisher(Float32MultiArray, args.fused_topic, 10)
        self.pub_base = self.create_publisher(Float32MultiArray, args.baseline_topic, 10)
        self.sub_dynamic = None
        if args.dynamic_truth_topic:
            self.sub_dynamic = self.create_subscription(
                Float32MultiArray,
                args.dynamic_truth_topic,
                self.on_dynamic_truth,
                10,
            )
        self.sub = self.create_subscription(
            PointCloud2,
            args.input_topic,
            self.on_cloud,
            qos_profile_sensor_data,
        )

        self.last_log = time.time()
        self.get_logger().info(
            f"grid={self.grid_w}x{self.grid_h}, res={self.res:.2f}, use_dl={self.use_dl}, "
            f"model_type={self.model_type}, "
            f"input={args.input_topic}, dynamic_truth={args.dynamic_truth_topic}, "
            f"path_safety={self.evaluate_path_safety}, goals={len(self.goal_cells)}, "
            f"sim_dropout={args.sim_dropout_rate:.2f}, sim_noise_xy={args.sim_noise_std:.3f}, "
            f"sim_noise_z={args.sim_noise_z_std:.3f}"
        )

    def on_dynamic_truth(self, msg: Float32MultiArray):
        data = np.asarray(msg.data, dtype=np.float32)
        if data.size < 3:
            self.dynamic_obs_world = []
            return
        usable = (data.size // 3) * 3
        data = data[:usable].reshape(-1, 3)
        self.dynamic_obs_world = [(float(x), float(y), float(r)) for x, y, r in data]

    @staticmethod
    def _new_path_stats():
        return {
            'total_goals': 0,
            'found_paths': 0,
            'unsafe_paths': 0,
            'collision_paths': 0,
            'sum_clearance_m': 0.0,
            'sum_risk': 0.0,
            'sum_length_m': 0.0,
        }

    def _parse_goal_cells(self, goal_set: str):
        goals = []
        if goal_set:
            parts = [p.strip() for p in goal_set.split(';') if p.strip()]
            for part in parts:
                try:
                    gx_s, gy_s = [x.strip() for x in part.split(',')]
                    gx = float(gx_s)
                    gy = float(gy_s)
                    gc = int(np.clip(math.floor((gx - self.x_min) / self.res), 0, self.grid_w - 1))
                    gr = int(np.clip(math.floor((gy - self.y_min) / self.res), 0, self.grid_h - 1))
                    goals.append((gr, gc))
                except Exception:
                    continue
        if not goals:
            defaults = [(80.0, 0.0), (80.0, 20.0), (80.0, -20.0), (100.0, 0.0)]
            for gx, gy in defaults:
                gc = int(np.clip(math.floor((gx - self.x_min) / self.res), 0, self.grid_w - 1))
                gr = int(np.clip(math.floor((gy - self.y_min) / self.res), 0, self.grid_h - 1))
                goals.append((gr, gc))
        return goals

    def _evaluate_path(self, path, gt_grid):
        if not path:
            return None
        pts = np.asarray(path, dtype=np.int32)
        rr = np.clip(pts[:, 0], 0, self.grid_h - 1)
        cc = np.clip(pts[:, 1], 0, self.grid_w - 1)
        unsafe = bool(np.any(gt_grid[rr, cc]))

        obs = np.argwhere(gt_grid)
        if obs.size == 0:
            min_clear = np.full((pts.shape[0],), self.grid_range, dtype=np.float32)
        else:
            dr = rr[:, None].astype(np.float32) - obs[None, :, 0].astype(np.float32)
            dc = cc[:, None].astype(np.float32) - obs[None, :, 1].astype(np.float32)
            dist = np.sqrt(dr * dr + dc * dc) * self.res
            min_clear = dist.min(axis=1)

        collision = bool(np.any(min_clear <= self.args.collision_margin_m))
        clearance_m = float(np.min(min_clear)) if min_clear.size > 0 else float(self.grid_range)
        risk = float(np.mean(np.exp(-min_clear / max(self.args.clearance_scale_m, 1e-3)))) if min_clear.size > 0 else 0.0
        length_m = float(max(0, len(path) - 1) * self.res)
        return {
            'unsafe': unsafe,
            'collision': collision,
            'clearance_m': clearance_m,
            'risk': risk,
            'length_m': length_m,
        }

    def _update_path_stats(self, method: str, result):
        st = self.path_stats[method]
        st['total_goals'] += 1
        if result is None:
            return
        st['found_paths'] += 1
        st['unsafe_paths'] += int(result['unsafe'])
        st['collision_paths'] += int(result['collision'])
        st['sum_clearance_m'] += float(result['clearance_m'])
        st['sum_risk'] += float(result['risk'])
        st['sum_length_m'] += float(result['length_m'])

    def _path_summary(self):
        out = {}
        for method, st in self.path_stats.items():
            total = max(1, int(st['total_goals']))
            found = int(st['found_paths'])
            den = max(1, found)
            out[method] = {
                'goals_total': int(st['total_goals']),
                'path_found_rate': float(found / total),
                'unsafe_path_rate': float(st['unsafe_paths'] / den),
                'collision_rate': float(st['collision_paths'] / den),
                'mean_clearance_m': float(st['sum_clearance_m'] / den),
                'mean_path_risk': float(st['sum_risk'] / den),
                'mean_path_length_m': float(st['sum_length_m'] / den),
            }
        return out

    def _build_ground_truth_grid(self, dynamic_obs_world) -> np.ndarray:
        gt = np.zeros((self.grid_h, self.grid_w), dtype=bool)

        all_obs = [(obs['x'], obs['y'], float(obs['radius'])) for obs in OBSTACLES_WORLD]
        if dynamic_obs_world:
            all_obs.extend(dynamic_obs_world)

        for ox, oy, rr in all_obs:
            dx = ox - self.args.wamv_x
            dy = oy - self.args.wamv_y
            cx = self.cy * dx + self.sy * dy
            cy = -self.sy * dx + self.cy * dy

            gx0 = max(0, int(math.floor((cx - rr - self.x_min) / self.res)))
            gx1 = min(self.grid_w - 1, int(math.floor((cx + rr - self.x_min) / self.res)))
            gy0 = max(0, int(math.floor((cy - rr - self.y_min) / self.res)))
            gy1 = min(self.grid_h - 1, int(math.floor((cy + rr - self.y_min) / self.res)))

            for gy in range(gy0, gy1 + 1):
                y = self.y_min + (gy + 0.5) * self.res
                for gx in range(gx0, gx1 + 1):
                    x = self.x_min + (gx + 0.5) * self.res
                    if (x - cx) ** 2 + (y - cy) ** 2 <= rr * rr:
                        gt[gy, gx] = True

        return gt

    def _to_xyz(self, msg: PointCloud2) -> np.ndarray:
        raw = pc2.read_points(msg, field_names=('x', 'y', 'z'), skip_nans=True)
        if isinstance(raw, np.ndarray):
            if raw.dtype.fields is not None:
                xyz = np.stack((raw['x'], raw['y'], raw['z']), axis=1)
            else:
                xyz = raw
            xyz = xyz.astype(np.float32, copy=False)
        else:
            xyz = np.asarray(list(raw), dtype=np.float32)

        if xyz.size == 0:
            return xyz
        finite = np.isfinite(xyz).all(axis=1)
        return xyz[finite]

    def _heuristic_prob(self, z: np.ndarray) -> np.ndarray:
        return 1.0 / (1.0 + np.exp(-(z - self.args.z_threshold) / self.args.z_scale))

    def _wave_terms(self, xyz: np.ndarray) -> dict:
        x = xyz[:, 0]
        y = xyz[:, 1]
        z = xyz[:, 2]
        radial = np.hypot(x, y)

        near = radial < min(120.0, self.grid_range)
        water_band = (z > -1.0) & (z < 2.0)
        mask = near & water_band
        if np.count_nonzero(mask) < 80:
            mask = water_band
        if np.count_nonzero(mask) < 50:
            mask = np.ones_like(z, dtype=bool)

        z_ref = z[mask]
        waterline = float(np.median(z_ref))
        mad = float(np.median(np.abs(z_ref - waterline)))
        wave_sigma = float(np.clip(1.4826 * mad, 0.04, 0.90))
        self.last_wave_sigma = wave_sigma

        z_rel = z - waterline
        z_norm_wave = z_rel / (wave_sigma + 1e-3)
        crest_margin = z - (waterline + 2.2 * wave_sigma)
        buoyancy_proxy = np.maximum(0.0, z_rel) * np.exp(-radial / 120.0)
        physics_occ_prob = _sigmoid_np((z_rel - 1.4 * wave_sigma) / (0.22 + 0.55 * wave_sigma))
        wave_likelihood = np.exp(-0.5 * (z_rel / (1.3 * wave_sigma + 1e-3)) ** 2)

        return {
            'x': x,
            'y': y,
            'z': z,
            'radial': radial,
            'abs_z': np.abs(z),
            'azimuth': np.arctan2(y, x),
            'z_rel_water': z_rel,
            'z_norm_wave': z_norm_wave,
            'crest_margin': crest_margin,
            'buoyancy_proxy': buoyancy_proxy,
            'physics_occ_prob': physics_occ_prob,
            'wave_likelihood': wave_likelihood,
        }

    def _feature_matrix_from_terms(self, terms: dict) -> np.ndarray:
        cols = []
        n = next(iter(terms.values())).shape[0]
        for name in self.feature_names:
            if name in terms:
                cols.append(terms[name])
            else:
                cols.append(np.zeros((n,), dtype=np.float32))
        return np.column_stack(cols).astype(np.float32)

    def _dl_prob_from_terms(self, terms: dict) -> np.ndarray:
        if not self.use_dl:
            return self._heuristic_prob(terms['z'])

        feat = self._feature_matrix_from_terms(terms)
        feat = (feat - self.mean) / self.std

        probs = np.empty((feat.shape[0],), dtype=np.float32)
        bs = 8192
        with torch.no_grad():
            for i in range(0, feat.shape[0], bs):
                xb = torch.from_numpy(feat[i:i + bs]).to(self.device)
                if self.model_type == 'physics_guided_net':
                    xg = xb[:, :self.geom_dim]
                    xp = xb[:, self.geom_dim:self.geom_dim + self.phys_dim]
                    logits = self.model(xg, xp)
                else:
                    logits = self.model(xb)
                p = torch.softmax(logits, dim=1)[:, 1]
                probs[i:i + bs] = p.detach().cpu().numpy()
        return probs

    def _physics_prob_from_terms(self, terms: dict) -> np.ndarray:
        # Physics prior: buoyancy-consistent high freeboard with low wave-likelihood.
        p_occ = terms['physics_occ_prob']
        p_nonwave = 1.0 - terms['wave_likelihood']
        return np.clip(0.65 * p_occ + 0.35 * p_nonwave, 0.0, 1.0)

    @staticmethod
    def _ds_binary_fusion(p_h, p_d, r_h, r_d):
        m1_o = r_h * p_h
        m1_f = r_h * (1.0 - p_h)
        m1_u = 1.0 - r_h

        m2_o = r_d * p_d
        m2_f = r_d * (1.0 - p_d)
        m2_u = 1.0 - r_d

        k = m1_o * m2_f + m1_f * m2_o
        den = 1.0 - k
        den = np.maximum(den, 1e-6)

        mo = (m1_o * m2_o + m1_o * m2_u + m1_u * m2_o) / den
        mf = (m1_f * m2_f + m1_f * m2_u + m1_u * m2_f) / den
        mu = (m1_u * m2_u) / den

        return np.clip(mo + 0.5 * mu, 0.0, 1.0), np.clip(k, 0.0, 1.0)

    @staticmethod
    def _ds_fuse_masses(m1_o, m1_f, m1_u, m2_o, m2_f, m2_u):
        k = m1_o * m2_f + m1_f * m2_o
        den = np.maximum(1.0 - k, 1e-6)
        mo = (m1_o * m2_o + m1_o * m2_u + m1_u * m2_o) / den
        mf = (m1_f * m2_f + m1_f * m2_u + m1_u * m2_f) / den
        mu = (m1_u * m2_u) / den
        mo = np.clip(mo, 0.0, 1.0)
        mf = np.clip(mf, 0.0, 1.0)
        mu = np.clip(mu, 0.0, 1.0)
        s = np.maximum(mo + mf + mu, 1e-6)
        return mo / s, mf / s, mu / s, np.clip(k, 0.0, 1.0)

    def on_cloud(self, msg: PointCloud2):
        xyz = self._to_xyz(msg)
        if xyz.size == 0:
            return

        # Optional synthetic degradation for generalization testing.
        if self.args.sim_dropout_rate > 0.0:
            keep = self.rng.random(xyz.shape[0]) >= self.args.sim_dropout_rate
            if np.count_nonzero(keep) < 100:
                return
            xyz = xyz[keep]

        if self.args.sim_noise_std > 0.0 or self.args.sim_noise_z_std > 0.0:
            xyz = xyz.copy()
            if self.args.sim_noise_std > 0.0:
                xyz[:, 0] += self.rng.normal(0.0, self.args.sim_noise_std, size=xyz.shape[0]).astype(np.float32)
                xyz[:, 1] += self.rng.normal(0.0, self.args.sim_noise_std, size=xyz.shape[0]).astype(np.float32)
            if self.args.sim_noise_z_std > 0.0:
                xyz[:, 2] += self.rng.normal(0.0, self.args.sim_noise_z_std, size=xyz.shape[0]).astype(np.float32)

        self.frames += 1

        x = xyz[:, 0]
        y = xyz[:, 1]
        z = xyz[:, 2]
        r = np.hypot(x, y)

        valid = (r <= self.grid_range) & (r >= self.args.eval_range_min)
        if np.count_nonzero(valid) < 100:
            return

        x = x[valid]
        y = y[valid]
        z = z[valid]
        xyz_valid = np.column_stack([x, y, z]).astype(np.float32)
        terms = self._wave_terms(xyz_valid)
        p_h = self._heuristic_prob(z)
        p_d = self._dl_prob_from_terms(terms)
        p_p = self._physics_prob_from_terms(terms)

        gx = np.floor((x - self.x_min) / self.res).astype(np.int32)
        gy = np.floor((y - self.y_min) / self.res).astype(np.int32)
        m = (gx >= 0) & (gx < self.grid_w) & (gy >= 0) & (gy < self.grid_h)
        if np.count_nonzero(m) < 100:
            return

        gx = gx[m]
        gy = gy[m]
        z = z[m]
        p_h = p_h[m]
        p_d = p_d[m]
        p_p = p_p[m]

        count = np.zeros((self.grid_h, self.grid_w), dtype=np.float32)
        sum_z = np.zeros((self.grid_h, self.grid_w), dtype=np.float32)
        sum_h = np.zeros((self.grid_h, self.grid_w), dtype=np.float32)
        sum_d = np.zeros((self.grid_h, self.grid_w), dtype=np.float32)
        sum_p = np.zeros((self.grid_h, self.grid_w), dtype=np.float32)

        np.add.at(count, (gy, gx), 1.0)
        np.add.at(sum_z, (gy, gx), z)
        np.add.at(sum_h, (gy, gx), p_h)
        np.add.at(sum_d, (gy, gx), p_d)
        np.add.at(sum_p, (gy, gx), p_p)

        observed = count >= self.args.min_points_per_cell
        if np.count_nonzero(observed) == 0:
            return

        p_h_cell = np.zeros_like(sum_h)
        p_d_cell = np.zeros_like(sum_d)
        p_p_cell = np.zeros_like(sum_p)
        p_h_cell[observed] = sum_h[observed] / count[observed]
        p_d_cell[observed] = sum_d[observed] / count[observed]
        p_p_cell[observed] = sum_p[observed] / count[observed]

        # Adaptive reliability from sea clutter, conflict and temporal stability.
        wave_ratio = float(np.mean((z > self.args.wave_z_min) & (z < self.args.wave_z_max)))
        density = np.clip(count / self.args.density_ref, 0.0, 1.0)
        prev = self.prev_fused

        conflict_hd = p_h_cell * (1.0 - p_d_cell) + (1.0 - p_h_cell) * p_d_cell
        conflict_hp = p_h_cell * (1.0 - p_p_cell) + (1.0 - p_h_cell) * p_p_cell
        conflict_dp = p_d_cell * (1.0 - p_p_cell) + (1.0 - p_d_cell) * p_p_cell
        conflict_all = (conflict_hd + conflict_hp + conflict_dp) / 3.0

        stability_d = 1.0 - np.abs(p_d_cell - prev)
        stability_p = 1.0 - np.abs(p_p_cell - prev)

        # Three-source adaptive reliability under sea clutter and conflict.
        r_h = np.clip(
            0.42 + 0.30 * (1.0 - wave_ratio) + 0.20 * density - 0.12 * conflict_all,
            0.20,
            0.95,
        )
        r_d = np.clip(
            0.28 + 0.48 * stability_d - 0.24 * conflict_hd + 0.12 * (1.0 - wave_ratio),
            0.05,
            0.93,
        )
        r_p = np.clip(
            0.32 + 0.44 * stability_p - 0.20 * conflict_hp + 0.14 * (1.0 - wave_ratio),
            0.08,
            0.94,
        )

        fused_hd, _ = self._ds_binary_fusion(p_h_cell, p_d_cell, r_h, r_d)
        r_hd = np.clip(0.5 * (r_h + r_d), 0.10, 0.95)
        fused_hdp, _ = self._ds_binary_fusion(fused_hd, p_p_cell, r_hd, r_p)

        trust_dl = np.clip((1.0 - conflict_hd) * stability_d, 0.0, 1.0)
        trust_phy = np.clip((1.0 - conflict_hp) * stability_p, 0.0, 1.0)
        blend = 0.18 + 0.46 * trust_dl + 0.24 * trust_phy
        prior_mix = 0.55 * p_h_cell + 0.45 * p_p_cell
        fused_raw = blend * fused_hdp + (1.0 - blend) * prior_mix
        # --- Temporal evidence-grid memory (D-S over time) ---
        decay = np.clip(
            self.args.memory_decay_base - self.args.memory_decay_wave * wave_ratio,
            0.55,
            0.985,
        )
        occ_decay = np.clip(
            decay * (1.0 - self.args.occupancy_leak * wave_ratio),
            0.50,
            0.985,
        )
        self.mem_mo *= occ_decay
        self.mem_mf *= decay
        self.mem_mu = np.clip(1.0 - self.mem_mo - self.mem_mf, 0.0, 1.0)

        rel_obs = np.clip(
            self.args.obs_reliability_bias
            + 0.20 * density[observed]
            + 0.14 * (1.0 - conflict_all[observed])
            + 0.10 * (1.0 - wave_ratio),
            0.08,
            0.75,
        )
        anti_occ = np.clip(
            0.70 - 0.55 * wave_ratio - 0.65 * conflict_all[observed],
            0.05,
            0.85,
        )
        anti_free = np.clip(
            0.55 + 0.35 * conflict_all[observed],
            0.30,
            0.90,
        )
        m2_o = rel_obs * anti_occ * fused_raw[observed]
        m2_f = rel_obs * anti_free * (1.0 - fused_raw[observed])
        m2_sum = m2_o + m2_f
        scale = np.ones_like(m2_sum)
        over = m2_sum > 0.98
        scale[over] = 0.98 / np.maximum(m2_sum[over], 1e-6)
        m2_o *= scale
        m2_f *= scale
        m2_u = 1.0 - rel_obs
        m2_u = np.clip(1.0 - m2_o - m2_f, 0.02, 1.0)

        obs_prev = prev[observed]
        local_forget = np.clip(
            self.args.motion_forget_gain * np.abs(fused_raw[observed] - obs_prev)
            + self.args.conflict_forget_gain * conflict_all[observed],
            0.0,
            0.75,
        )
        m1_o = self.mem_mo[observed] * (1.0 - local_forget)
        m1_f = self.mem_mf[observed] * (1.0 - 0.65 * local_forget)
        m1_u = np.clip(1.0 - m1_o - m1_f, 0.0, 1.0)
        mo_new, mf_new, mu_new, _ = self._ds_fuse_masses(m1_o, m1_f, m1_u, m2_o, m2_f, m2_u)
        self.mem_mo[observed] = mo_new
        self.mem_mf[observed] = mf_new
        self.mem_mu[observed] = mu_new

        fused_mem = np.clip(self.mem_mo + 0.5 * self.mem_mu, 0.0, 1.0)
        fused = prev.copy()
        fused[observed] = self.temporal_alpha * fused_mem[observed] + (1.0 - self.temporal_alpha) * prev[observed]
        self.prev_fused = fused

        # Evaluation on observed cells only.
        gt_grid = self._build_ground_truth_grid(self.dynamic_obs_world)
        gt = gt_grid[observed].astype(np.int64)
        pred_base = (p_h_cell[observed] >= self.args.occ_threshold).astype(np.int64)
        pred_cam = (p_d_cell[observed] >= self.args.occ_threshold).astype(np.int64)
        pred_other = (p_p_cell[observed] >= self.args.occ_threshold).astype(np.int64)
        uncertainty = np.abs(p_d_cell - p_p_cell)
        obs_count = count[observed]
        obs_density = np.clip(obs_count / self.args.recall_density_ref, 0.0, 1.0)
        tau_fuse = np.clip(
            self.args.occ_threshold
            + self.args.fusion_threshold_bias
            + 0.05 * conflict_all[observed]
            + 0.03 * uncertainty[observed]
            + 0.06 * wave_ratio,
            0.48,
            0.95,
        )
        tau_fuse = np.clip(
            tau_fuse
            - self.args.temporal_recall_boost
            - self.args.density_recall_gain * obs_density,
            0.50,
            0.95,
        )
        fused_raw_grid = prev.copy()
        fused_raw_grid[observed] = fused_raw[observed]
        decision_prob = np.clip(
            self.args.temporal_decision_blend * fused
            + (1.0 - self.args.temporal_decision_blend) * fused_raw_grid,
            0.0,
            1.0,
        )
        tau_low = np.clip(
            tau_fuse - self.args.hysteresis_margin - 0.02 * wave_ratio,
            0.35,
            0.92,
        )
        prev_occ = self.mem_occ_state[observed]
        occ_hys = np.where(prev_occ, decision_prob[observed] >= tau_low, decision_prob[observed] >= tau_fuse)
        z_mean_obs = np.zeros_like(obs_count)
        z_mean_obs = sum_z[observed] / np.maximum(obs_count, 1.0)
        recall_score = (
            0.55 * fused_raw[observed]
            + 0.25 * p_d_cell[observed]
            + 0.20 * p_p_cell[observed]
        )
        recall_gate = (
            (recall_score >= self.args.recall_rescue_threshold)
            & (obs_density >= self.args.recall_density_min)
            & (z_mean_obs >= self.args.recall_z_min)
            & (conflict_all[observed] <= self.args.recall_conflict_max)
        )
        occ_now = occ_hys | recall_gate
        self.mem_occ_state[observed] = occ_now
        pred_fuse = occ_now.astype(np.int64)

        confusion_update(self.cm_baseline, gt, pred_base)
        confusion_update(self.cm_camera, gt, pred_cam)
        confusion_update(self.cm_other, gt, pred_other)
        confusion_update(self.cm_fusion, gt, pred_fuse)
        self.eval_frames += 1

        if self.evaluate_path_safety:
            occ_base = np.full_like(prev, 0.5, dtype=np.float32)
            occ_base[observed] = p_h_cell[observed]
            occ_cam = np.full_like(prev, 0.5, dtype=np.float32)
            occ_cam[observed] = p_d_cell[observed]
            occ_other = np.full_like(prev, 0.5, dtype=np.float32)
            occ_other[observed] = p_p_cell[observed]
            unk_base = np.full_like(prev, self.args.baseline_unknown_prior, dtype=np.float32)
            unk_cam = np.full_like(prev, self.args.baseline_unknown_prior, dtype=np.float32)
            unk_other = np.full_like(prev, self.args.baseline_unknown_prior, dtype=np.float32)
            obs_density_base = np.clip(count / max(self.args.baseline_density_ref, 1e-6), 0.0, 1.0)
            unk_base[observed] = np.clip(1.0 - obs_density_base[observed], 0.05, 0.95)
            unk_cam[observed] = np.clip(1.0 - obs_density_base[observed], 0.05, 0.95)
            unk_other[observed] = np.clip(1.0 - obs_density_base[observed], 0.05, 0.95)

            occ_fuse = fused.astype(np.float32, copy=False)
            unk_fuse = np.clip(self.mem_mu.astype(np.float32, copy=False), 0.0, 1.0)
            unk_fuse = np.maximum(unk_fuse, np.where(observed, 0.0, 0.85).astype(np.float32))

            for goal in self.goal_cells:
                path_b, _ = SafePathPlanner.plan(
                    occ_base,
                    unk_base,
                    self.start_cell,
                    goal,
                    impassable_threshold=self.args.planner_impassable_threshold,
                    unknown_cost_factor=self.args.planner_unknown_cost_baseline,
                    occupied_cost_factor=self.args.planner_occupied_cost,
                )
                path_c, _ = SafePathPlanner.plan(
                    occ_cam,
                    unk_cam,
                    self.start_cell,
                    goal,
                    impassable_threshold=self.args.planner_impassable_threshold,
                    unknown_cost_factor=self.args.planner_unknown_cost_baseline,
                    occupied_cost_factor=self.args.planner_occupied_cost,
                )
                path_o, _ = SafePathPlanner.plan(
                    occ_other,
                    unk_other,
                    self.start_cell,
                    goal,
                    impassable_threshold=self.args.planner_impassable_threshold,
                    unknown_cost_factor=self.args.planner_unknown_cost_baseline,
                    occupied_cost_factor=self.args.planner_occupied_cost,
                )
                path_f, _ = SafePathPlanner.plan(
                    occ_fuse,
                    unk_fuse,
                    self.start_cell,
                    goal,
                    impassable_threshold=self.args.planner_impassable_threshold,
                    unknown_cost_factor=self.args.planner_unknown_cost_fusion,
                    occupied_cost_factor=self.args.planner_occupied_cost,
                )
                self._update_path_stats('baseline', self._evaluate_path(path_b, gt_grid))
                self._update_path_stats('camera_only', self._evaluate_path(path_c, gt_grid))
                self._update_path_stats('other_sensor_only', self._evaluate_path(path_o, gt_grid))
                self._update_path_stats('adaptive_fusion', self._evaluate_path(path_f, gt_grid))

        # Publish probability grids for visualization/debug
        bmsg = Float32MultiArray()
        bmsg.data = p_h_cell.flatten().astype(np.float32).tolist()
        self.pub_base.publish(bmsg)

        fmsg = Float32MultiArray()
        fmsg.data = fused.flatten().astype(np.float32).tolist()
        self.pub_fused.publish(fmsg)

        now = time.time()
        if now - self.last_log >= 2.0:
            mb = metrics_from_confusion(self.cm_baseline)
            mc = metrics_from_confusion(self.cm_camera)
            mo = metrics_from_confusion(self.cm_other)
            mf = metrics_from_confusion(self.cm_fusion)
            self.get_logger().info(
                f"frames={self.frames}, eval_frames={self.eval_frames}, wave_ratio={wave_ratio:.3f}, "
                f"wave_sigma={self.last_wave_sigma:.3f} | "
                f"base(mis={mb['misclassification_rate']:.4f}, FAR={mb['false_alarm_rate']:.4f}) | "
                f"cam(mis={mc['misclassification_rate']:.4f}, FAR={mc['false_alarm_rate']:.4f}) | "
                f"other(mis={mo['misclassification_rate']:.4f}, FAR={mo['false_alarm_rate']:.4f}) | "
                f"fusion(mis={mf['misclassification_rate']:.4f}, FAR={mf['false_alarm_rate']:.4f})"
            )
            if self.evaluate_path_safety:
                ps = self._path_summary()
                pb = ps['baseline']
                pf = ps['adaptive_fusion']
                self.get_logger().info(
                    f"path baseline(found={pb['path_found_rate']:.3f}, col={pb['collision_rate']:.3f}, "
                    f"clr={pb['mean_clearance_m']:.2f}m) | "
                    f"fusion(found={pf['path_found_rate']:.3f}, col={pf['collision_rate']:.3f}, "
                    f"clr={pf['mean_clearance_m']:.2f}m)"
                )
            self.last_log = now

    def summary(self) -> tuple[dict, dict]:
        return metrics_from_confusion(self.cm_baseline), metrics_from_confusion(self.cm_fusion)

    def path_summary(self):
        return self._path_summary()

    def branch_summary(self):
        return {
            'baseline': metrics_from_confusion(self.cm_baseline),
            'camera_only': metrics_from_confusion(self.cm_camera),
            'other_sensor_only': metrics_from_confusion(self.cm_other),
            'adaptive_fusion': metrics_from_confusion(self.cm_fusion),
        }


def parse_args():
    p = argparse.ArgumentParser(description='Adaptive evidence-grid fusion evaluation')
    p.add_argument('--input-topic', default='/wamv/sensors/lidars/lidar_wamv_sensor/points')
    p.add_argument('--fused-topic', default='/mass/evidence_grid_adaptive')
    p.add_argument('--baseline-topic', default='/mass/evidence_grid_baseline')
    p.add_argument('--dynamic-truth-topic', default='/mass/dynamic_obstacles_world')
    p.add_argument('--model', default='~/vrx_ws/src/mass_perception/models/pointnet_lite_obstacle.pt')
    p.add_argument('--json-out', default='')

    p.add_argument('--duration', type=float, default=70.0)
    p.add_argument('--grid-range', type=float, default=100.0)
    p.add_argument('--grid-resolution', type=float, default=4.0)
    p.add_argument('--eval-range-min', type=float, default=10.0)

    p.add_argument('--z-threshold', type=float, default=1.5)
    p.add_argument('--z-scale', type=float, default=0.35)
    p.add_argument('--occ-threshold', type=float, default=0.5)
    p.add_argument('--fusion-threshold-bias', type=float, default=0.02)
    p.add_argument('--min-points-per-cell', type=int, default=3)

    p.add_argument('--wave-z-min', type=float, default=0.1)
    p.add_argument('--wave-z-max', type=float, default=1.4)
    p.add_argument('--density-ref', type=float, default=30.0)
    p.add_argument('--temporal-alpha', type=float, default=0.72)
    p.add_argument('--memory-decay-base', type=float, default=0.90)
    p.add_argument('--memory-decay-wave', type=float, default=0.25)
    p.add_argument('--occupancy-leak', type=float, default=0.35)
    p.add_argument('--motion-forget-gain', type=float, default=0.50)
    p.add_argument('--conflict-forget-gain', type=float, default=0.35)
    p.add_argument('--obs-reliability-bias', type=float, default=0.22)
    p.add_argument('--hysteresis-margin', type=float, default=0.04)
    p.add_argument('--temporal-decision-blend', type=float, default=0.62)
    p.add_argument('--temporal-recall-boost', type=float, default=0.03)
    p.add_argument('--density-recall-gain', type=float, default=0.04)
    p.add_argument('--recall-density-ref', type=float, default=6.0)
    p.add_argument('--recall-density-min', type=float, default=0.35)
    p.add_argument('--recall-rescue-threshold', type=float, default=0.60)
    p.add_argument('--recall-z-min', type=float, default=1.45)
    p.add_argument('--recall-conflict-max', type=float, default=0.45)
    p.add_argument('--evaluate-path-safety', action='store_true')
    p.add_argument('--goal-set', default='80,0;80,20;80,-20;100,0')
    p.add_argument('--planner-occupied-cost', type=float, default=10.0)
    p.add_argument('--planner-unknown-cost-baseline', type=float, default=0.8)
    p.add_argument('--planner-unknown-cost-fusion', type=float, default=3.0)
    p.add_argument('--planner-impassable-threshold', type=float, default=0.72)
    p.add_argument('--baseline-unknown-prior', type=float, default=0.55)
    p.add_argument('--baseline-density-ref', type=float, default=6.0)
    p.add_argument('--collision-margin-m', type=float, default=2.0)
    p.add_argument('--clearance-scale-m', type=float, default=8.0)
    p.add_argument('--sim-dropout-rate', type=float, default=0.0)
    p.add_argument('--sim-noise-std', type=float, default=0.0)
    p.add_argument('--sim-noise-z-std', type=float, default=0.0)
    p.add_argument('--sim-seed', type=int, default=1234)

    p.add_argument('--wamv-x', type=float, default=-532.0)
    p.add_argument('--wamv-y', type=float, default=162.0)
    p.add_argument('--wamv-yaw', type=float, default=1.0)
    p.add_argument('--sensor-yaw-offset', type=float, default=-3.107)
    return p.parse_args()


def main():
    args = parse_args()
    args.model = str(Path(args.model).expanduser())

    rclpy.init()
    node = AdaptiveEvidenceGridEval(args)

    t_end = time.time() + args.duration
    try:
        while rclpy.ok() and time.time() < t_end:
            rclpy.spin_once(node, timeout_sec=0.1)
    finally:
        branches = node.branch_summary()
        mb = branches['baseline']
        mc = branches['camera_only']
        mo = branches['other_sensor_only']
        mf = branches['adaptive_fusion']
        path_summary = node.path_summary() if args.evaluate_path_safety else None
        print('\n=== Evidence Grid Evaluation Summary ===')
        print(
            f"Baseline(z-threshold): mis={mb['misclassification_rate']:.6f}, "
            f"FAR={mb['false_alarm_rate']:.6f}, prec={mb['precision']:.6f}, rec={mb['recall']:.6f}, "
            f"tp={mb['tp']} tn={mb['tn']} fp={mb['fp']} fn={mb['fn']}"
        )
        print(
            f"Camera-only branch:   mis={mc['misclassification_rate']:.6f}, "
            f"FAR={mc['false_alarm_rate']:.6f}, prec={mc['precision']:.6f}, rec={mc['recall']:.6f}, "
            f"tp={mc['tp']} tn={mc['tn']} fp={mc['fp']} fn={mc['fn']}"
        )
        print(
            f"Other-sensor branch:  mis={mo['misclassification_rate']:.6f}, "
            f"FAR={mo['false_alarm_rate']:.6f}, prec={mo['precision']:.6f}, rec={mo['recall']:.6f}, "
            f"tp={mo['tp']} tn={mo['tn']} fp={mo['fp']} fn={mo['fn']}"
        )
        print(
            f"Adaptive fusion:      mis={mf['misclassification_rate']:.6f}, "
            f"FAR={mf['false_alarm_rate']:.6f}, prec={mf['precision']:.6f}, rec={mf['recall']:.6f}, "
            f"tp={mf['tp']} tn={mf['tn']} fp={mf['fp']} fn={mf['fn']}"
        )
        if path_summary is not None:
            pb = path_summary['baseline']
            pf = path_summary['adaptive_fusion']
            print(
                f"PathSafety baseline: found={pb['path_found_rate']:.6f}, unsafe={pb['unsafe_path_rate']:.6f}, "
                f"collision={pb['collision_rate']:.6f}, clear={pb['mean_clearance_m']:.3f}m, "
                f"risk={pb['mean_path_risk']:.6f}"
            )
            print(
                f"PathSafety fusion:   found={pf['path_found_rate']:.6f}, unsafe={pf['unsafe_path_rate']:.6f}, "
                f"collision={pf['collision_rate']:.6f}, clear={pf['mean_clearance_m']:.3f}m, "
                f"risk={pf['mean_path_risk']:.6f}"
            )
        if args.json_out:
            out = {
                'baseline': mb,
                'camera_only': mc,
                'other_sensor_only': mo,
                'adaptive_fusion': mf,
                'duration': args.duration,
                'occ_threshold': args.occ_threshold,
                'grid_range': args.grid_range,
                'grid_resolution': args.grid_resolution,
                'dynamic_truth_topic': args.dynamic_truth_topic,
            }
            if path_summary is not None:
                out['path_safety'] = path_summary
            Path(args.json_out).expanduser().write_text(json.dumps(out, indent=2), encoding='utf-8')
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
