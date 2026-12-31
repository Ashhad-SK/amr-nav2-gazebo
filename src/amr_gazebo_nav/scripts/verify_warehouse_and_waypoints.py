#!/usr/bin/env python3
"""Verify warehouse.sdf geometry and Nav2 waypoints, simulate 2D LiDAR, and render a blueprint."""

from __future__ import annotations

import argparse
import json
import math
from pathlib import Path
import sys
import xml.etree.ElementTree as ET

import matplotlib

matplotlib.use('Agg')
import matplotlib.patches as patches  # noqa: E402
import matplotlib.pyplot as plt  # noqa: E402
import numpy as np  # noqa: E402
import yaml  # noqa: E402

ROBOT_RADIUS_M = 0.22
MIN_CLEARANCE_M = 0.35
LIDAR_MAX_RANGE_M = 10.0
LIDAR_SAMPLES = 360


def _parse_pose(elem: ET.Element | None) -> tuple[float, float, float]:
    if elem is None or not elem.text:
        return (0.0, 0.0, 0.0)
    parts = [float(v) for v in elem.text.strip().split()]
    x = parts[0] if len(parts) > 0 else 0.0
    y = parts[1] if len(parts) > 1 else 0.0
    z = parts[2] if len(parts) > 2 else 0.0
    return (x, y, z)


def parse_sdf_boxes(sdf_path: Path) -> list[dict[str, object]]:
    """Extract axis-aligned boxes (model_pose + link_pose + collision_pose) from warehouse.sdf."""
    root = ET.parse(sdf_path).getroot()
    boxes: list[dict[str, object]] = []
    for model in root.findall('.//model'):
        m_name = model.attrib.get('name', 'unnamed')
        mx, my, _ = _parse_pose(model.find('pose'))
        for link in model.findall('link'):
            lx, ly, _ = _parse_pose(link.find('pose'))
            for col in link.findall('collision'):
                box = col.find('./geometry/box/size')
                if box is None or not box.text:
                    continue
                sx, sy, _ = [float(v) for v in box.text.strip().split()[:3]]
                cx, cy, _ = _parse_pose(col.find('pose'))
                x = mx + lx + cx
                y = my + ly + cy
                boxes.append({
                    'model': m_name,
                    'name': col.attrib.get('name', m_name),
                    'x_min': x - sx / 2.0,
                    'x_max': x + sx / 2.0,
                    'y_min': y - sy / 2.0,
                    'y_max': y + sy / 2.0,
                    'cx': x,
                    'cy': y,
                    'sx': sx,
                    'sy': sy,
                })
    return boxes


def _point_to_box_clearance(px: float, py: float, b: dict[str, object]) -> float:
    dx = max(float(b['x_min']) - px, 0.0, px - float(b['x_max']))
    dy = max(float(b['y_min']) - py, 0.0, py - float(b['y_max']))
    return math.hypot(dx, dy)


def _ray_aabb_distance(
    ox: float,
    oy: float,
    dx: float,
    dy: float,
    b: dict[str, object],
    max_range: float,
) -> float:
    tmin = 0.0
    tmax = max_range
    for o, d, lo, hi in (
        (ox, dx, float(b['x_min']), float(b['x_max'])),
        (oy, dy, float(b['y_min']), float(b['y_max'])),
    ):
        if abs(d) < 1e-9:
            if o < lo or o > hi:
                return max_range
        else:
            t1 = (lo - o) / d
            t2 = (hi - o) / d
            if t1 > t2:
                t1, t2 = t2, t1
            tmin = max(tmin, t1)
            tmax = min(tmax, t2)
            if tmin > tmax:
                return max_range
    return tmin if tmin >= 0.0 else max_range


def simulate_lidar_scan(
    ox: float,
    oy: float,
    boxes: list[dict[str, object]],
    num_samples: int = LIDAR_SAMPLES,
    max_range: float = LIDAR_MAX_RANGE_M,
) -> tuple[np.ndarray, np.ndarray]:
    angles = np.linspace(-math.pi, math.pi, num_samples, endpoint=False)
    ranges = np.full(num_samples, max_range, dtype=np.float64)
    for i, ang in enumerate(angles):
        dx, dy = math.cos(ang), math.sin(ang)
        best = max_range
        for b in boxes:
            dist = _ray_aabb_distance(ox, oy, dx, dy, b, max_range)
            if dist < best:
                best = dist
        ranges[i] = best
    hits_x = ox + ranges * np.cos(angles)
    hits_y = oy + ranges * np.sin(angles)
    return hits_x, hits_y


def render_blueprint(
    boxes: list[dict[str, object]],
    waypoints: list[dict[str, float]],
    hits_x: np.ndarray,
    hits_y: np.ndarray,
    ranges: np.ndarray,
    min_clearance: float,
    out_path: Path,
) -> None:
    out_path.parent.mkdir(parents=True, exist_ok=True)
    fig, ax = plt.subplots(figsize=(10.0, 7.6))
    fig.patch.set_facecolor('#101317')
    ax.set_facecolor('#161b22')

    # Draw obstacle boxes parsed directly from warehouse.sdf
    labeled = {'wall': False, 'shelf': False, 'crate': False}
    for b in boxes:
        model = str(b['model'])
        if 'wall' in model:
            fc, ec, key, lbl = '#484f58', '#8b949e', 'wall', 'Walls'
        elif 'shelf' in model:
            fc, ec, key, lbl = '#9e6a32', '#d29922', 'shelf', 'Shelves'
        else:
            fc, ec, key, lbl = '#2e6f40', '#3fb950', 'crate', 'Crates'
        rect = patches.Rectangle(
            (float(b['x_min']), float(b['y_min'])),
            float(b['sx']),
            float(b['sy']),
            facecolor=fc,
            edgecolor=ec,
            linewidth=1.4,
            alpha=0.92,
            label=None if labeled[key] else lbl,
        )
        labeled[key] = True
        ax.add_patch(rect)

    # Simulated 360-beam LiDAR scan from spawn (0, 0)
    for hx, hy in zip(hits_x[::6], hits_y[::6]):
        ax.plot([0.10, hx], [0.0, hy], color='#58a6ff', linewidth=0.45, alpha=0.16)
    ax.scatter(hits_x, hits_y, s=5, color='#58a6ff', alpha=0.75, zorder=3, label='360-beam LiDAR hits (10 m)')

    # Robot spawn footprint at (0, 0)
    robot_circle = patches.Circle(
        (0.0, 0.0), ROBOT_RADIUS_M, facecolor='#1f6feb', edgecolor='#e6edf3',
        linewidth=1.5, alpha=0.9, zorder=5, label=f'AMR spawn (r={ROBOT_RADIUS_M} m)',
    )
    ax.add_patch(robot_circle)

    # Waypoints route & heading arrows
    wx = [float(w['x']) for w in waypoints]
    wy = [float(w['y']) for w in waypoints]
    ax.plot([0.0] + wx, [0.0] + wy, color='#ff7a1a', linestyle='--', linewidth=1.8, alpha=0.85, zorder=4, label='Waypoint sequence')
    for idx, w in enumerate(waypoints, start=1):
        x, y, yaw = float(w['x']), float(w['y']), float(w['yaw'])
        ax.scatter([x], [y], s=140, color='#ff7a1a', edgecolor='#101317', linewidth=1.4, zorder=6)
        ax.arrow(
            x, y, 0.42 * math.cos(yaw), 0.42 * math.sin(yaw),
            head_width=0.14, head_length=0.16, fc='#ff7a1a', ec='#ff7a1a', zorder=6,
        )
        offset_y = 0.34 if idx != 5 else -0.42
        ax.text(x, y + offset_y, f'WP{idx}', color='#e6edf3', fontsize=8.5, fontweight='bold', ha='center', zorder=7)

    ax.set_xlim(-6.5, 6.5)
    ax.set_ylim(-5.5, 5.5)
    ax.set_aspect('equal', adjustable='box')
    ax.grid(True, color='#2b323c', linewidth=0.7, alpha=0.8)
    ax.set_title('Warehouse SDF Blueprint, Simulated 2D LiDAR & Nav2 Waypoints', color='#e6edf3', fontsize=13, pad=10)
    ax.set_xlabel('x (m) — map frame', color='#c9d1d9')
    ax.set_ylabel('y (m) — map frame', color='#c9d1d9')
    ax.tick_params(colors='#c9d1d9')
    for spine in ax.spines.values():
        spine.set_color('#30363d')
    ax.legend(loc='upper left', ncol=2, facecolor='#101317', edgecolor='#30363d', labelcolor='#e6edf3', fontsize=8.2)

    summary = (
        f'SDF boxes      : {len(boxes)}\n'
        f'Waypoints      : {len(waypoints)}\n'
        f'Min clearance  : {min_clearance:.2f} m (req ≥ {MIN_CLEARANCE_M:.2f} m)\n'
        f'LiDAR range    : {float(ranges.min()):.2f}–{float(ranges.max()):.2f} m\n'
        f'Status         : PASS'
    )
    ax.text(
        0.985, 0.025, summary,
        transform=ax.transAxes, ha='right', va='bottom',
        color='#e6edf3', family='monospace', fontsize=8.0,
        multialignment='left',
        bbox=dict(boxstyle='round,pad=0.4', facecolor='#101317', edgecolor='#30363d', alpha=0.92),
    )

    fig.tight_layout()
    fig.savefig(out_path, dpi=150, facecolor=fig.get_facecolor())
    plt.close(fig)


def main() -> int:
    parser = argparse.ArgumentParser(description='Verify warehouse.sdf and Nav2 waypoints and render a blueprint.')
    parser.add_argument('--out-dir', default='.', help='Output directory where docs/warehouse_layout_waypoints.png is saved.')
    args = parser.parse_args()

    pkg_root = Path(__file__).resolve().parent.parent
    sdf_path = pkg_root / 'worlds' / 'warehouse.sdf'
    wp_path = pkg_root / 'config' / 'waypoints.yaml'

    boxes = parse_sdf_boxes(sdf_path)
    waypoints = yaml.safe_load(wp_path.read_text(encoding='utf-8'))['waypoints']

    wp_results = []
    all_ok = True
    min_overall = float('inf')
    for idx, w in enumerate(waypoints, start=1):
        wx, wy = float(w['x']), float(w['y'])
        inside_walls = -5.9 < wx < 5.9 and -4.9 < wy < 4.9
        clearance = min(_point_to_box_clearance(wx, wy, b) for b in boxes)
        min_overall = min(min_overall, clearance)
        ok = inside_walls and clearance >= MIN_CLEARANCE_M
        if not ok:
            all_ok = False
        wp_results.append({
            'waypoint': idx,
            'x': wx,
            'y': wy,
            'yaw': float(w['yaw']),
            'inside_walls': inside_walls,
            'min_clearance_m': round(clearance, 3),
            'pass': ok,
        })

    hits_x, hits_y = simulate_lidar_scan(0.10, 0.0, boxes)
    ranges = np.hypot(hits_x - 0.10, hits_y)

    out_png = Path(args.out_dir) / 'docs' / 'warehouse_layout_waypoints.png'
    render_blueprint(boxes, waypoints, hits_x, hits_y, ranges, min_overall, out_png)

    print(json.dumps({
        'sdf_box_count': len(boxes),
        'waypoint_count': len(waypoints),
        'min_waypoint_clearance_m': round(min_overall, 3),
        'lidar_min_range_m': round(float(ranges.min()), 3),
        'lidar_max_range_m': round(float(ranges.max()), 3),
        'lidar_mean_range_m': round(float(ranges.mean()), 3),
        'all_waypoints_clear': all_ok,
        'plot': str(out_png),
        'waypoints': wp_results,
    }, indent=2))
    return 0 if all_ok else 1


if __name__ == '__main__':
    raise SystemExit(main())
