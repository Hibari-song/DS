#!/usr/bin/env python3
"""Run several MASS sim groups and record UI MP4 clips."""

from __future__ import annotations

import argparse
import json
import os
import signal
import subprocess
import sys
import time
from pathlib import Path


GROUPS = [
    {
        'name': 'G1_clear_slight',
        'weather_condition': 0,
        'sea_state': 2,
    },
    {
        'name': 'G2_densefog_rough',
        'weather_condition': 2,
        'sea_state': 4,
    },
    {
        'name': 'G3_heavyrain_high',
        'weather_condition': 4,
        'sea_state': 6,
    },
]


def sh(cmd: str, check=True):
    return subprocess.run(['bash', '-lc', cmd], check=check)


def sh_out(cmd: str):
    return subprocess.check_output(['bash', '-lc', cmd], text=True)


def ensure_vrx_running():
    probe = "source /opt/ros/humble/setup.bash && source /home/zihao/vrx_ws/install/setup.bash && ros2 topic list"
    out = sh_out(probe)
    if '/wamv/sensors/lidars/lidar_wamv_sensor/points' in out:
        return
    launch = (
        "source /opt/ros/humble/setup.bash && source /home/zihao/vrx_ws/install/setup.bash && "
        "setsid ros2 launch vrx_gz competition.launch.py world:=sydney_regatta_obstacles headless:=true "
        "> /tmp/vrx_ui_groups.log 2>&1 &"
    )
    sh(launch)
    time.sleep(22)
    out = sh_out(probe)
    if '/wamv/sensors/lidars/lidar_wamv_sensor/points' not in out:
        raise RuntimeError('VRX lidar topic not found')


def stop_mass_perception():
    sh("pkill -f 'ros2 launch mass_perception mass_perception.launch.py' || true", check=False)
    sh("pkill -f '/mass_perception/sensor_fusion_node' || true", check=False)
    sh("pkill -f '/mass_perception/target_identification_node' || true", check=False)
    sh("pkill -f '/mass_perception/data_compression_node' || true", check=False)
    time.sleep(1.0)


def launch_mass_perception(group_name: str, weather: int, sea_state: int):
    log_path = f'/tmp/mass_perception_{group_name}.log'
    cmd = (
        "source /opt/ros/humble/setup.bash && source /home/zihao/vrx_ws/install/setup.bash && "
        "ros2 launch mass_perception mass_perception.launch.py "
        "radar_enabled:=false camera_enabled:=false prefer_scan:=false "
        "algorithm_level:=3 grid_width:=400.0 grid_height:=400.0 grid_resolution:=2.0 fusion_update_rate:=2.0 "
        f"weather_condition:={weather} sea_state:={sea_state} "
        f"> {log_path} 2>&1"
    )
    p = subprocess.Popen(['bash', '-lc', cmd], preexec_fn=os.setsid)
    return p, log_path


def wait_mass_data(timeout=35.0):
    """Wait until one real /mass/bpa_grid message is received."""
    t0 = time.time()
    while time.time() - t0 < timeout:
        cmd = (
            "source /opt/ros/humble/setup.bash && source /home/zihao/vrx_ws/install/setup.bash && "
            "timeout 8 ros2 topic echo /mass/bpa_grid --once > /tmp/mass_bpa_once.log 2>&1"
        )
        rc = subprocess.run(['bash', '-lc', cmd], check=False)
        if rc.returncode == 0:
            return True
        time.sleep(1.0)
    return False


def run_recorder(out_file: Path, duration: float, fps: float):
    cmd = (
        "source /opt/ros/humble/setup.bash && source /home/zihao/vrx_ws/install/setup.bash && "
        f"python3 /home/zihao/vrx_ws/src/mass_perception/scripts/mass_viz_record_mp4.py "
        f"--out {out_file} --duration {duration} --fps {fps} --topic-timeout 45 "
    )
    return sh(cmd, check=True)


def main():
    ap = argparse.ArgumentParser(description='Run several MASS UI MP4 recordings')
    ap.add_argument('--out-dir', default='~/vrx_ws/src/mass_perception/results/ui_videos/groups')
    ap.add_argument('--duration', type=float, default=18.0)
    ap.add_argument('--fps', type=float, default=5.0)
    ap.add_argument('--start-index', type=int, default=1)
    ap.add_argument('--end-index', type=int, default=len(GROUPS))
    args = ap.parse_args()

    out_dir = Path(args.out_dir).expanduser()
    out_dir.mkdir(parents=True, exist_ok=True)
    manifest = []

    ensure_vrx_running()

    sidx = max(1, args.start_index)
    eidx = min(len(GROUPS), args.end_index)
    if sidx > eidx:
        raise ValueError('start-index must be <= end-index')

    for idx, g in enumerate(GROUPS, start=1):
        if idx < sidx or idx > eidx:
            continue
        name = g['name']
        print(f'[{idx}/{len(GROUPS)}] start group={name} weather={g["weather_condition"]} sea={g["sea_state"]}')

        stop_mass_perception()
        proc, log_path = launch_mass_perception(name, g['weather_condition'], g['sea_state'])

        if not wait_mass_data(timeout=45.0):
            raise RuntimeError(f'/mass/bpa_grid not available for {name}, log={log_path}')

        out_file = out_dir / f'{idx:02d}_{name}.mp4'
        run_recorder(out_file, duration=args.duration, fps=args.fps)

        manifest.append({
            'group': name,
            'weather_condition': g['weather_condition'],
            'sea_state': g['sea_state'],
            'video': str(out_file),
            'log': log_path,
        })

        # Stop group-specific perception node before next group.
        try:
            os.killpg(os.getpgid(proc.pid), signal.SIGTERM)
        except Exception:
            pass
        time.sleep(1.0)

    # Relaunch default perception settings for normal usage.
    stop_mass_perception()
    _p, default_log = launch_mass_perception('default_restore', weather=0, sea_state=2)
    if wait_mass_data(timeout=45.0):
        print('restored default mass_perception')
    else:
        print('warning: default mass_perception restore timeout')

    manifest_path = out_dir / 'ui_video_manifest.json'
    manifest_path.write_text(json.dumps(manifest, indent=2), encoding='utf-8')
    print(f'Videos saved in: {out_dir}')
    print(f'Manifest: {manifest_path}')


if __name__ == '__main__':
    main()
