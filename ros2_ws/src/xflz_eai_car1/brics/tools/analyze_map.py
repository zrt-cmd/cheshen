#!/usr/bin/env python3
"""Map quality analyzer for brics mapping diagnosis.

Reads a nav2_map_server PGM (P5 binary) + YAML, and outputs quantifiable
indicators used as Before/After comparison in brics/TODO.md:
  1. Wall thickness (double-wall / thick-wall detection)  -- problem B
  2. Corner angles via Hough lines                         -- problem A
  3. Map extent vs real field size (1800x3600 mm)

Usage:
  python3 analyze_map.py <map_prefix>   # e.g. maps/brics_field_BEFORE
"""
import sys
import os
import math
import numpy as np


def read_pgm(path):
    with open(path, 'rb') as f:
        magic = f.readline().strip()          # P5
        while True:
            line = f.readline()
            if not line.startswith(b'#'):
                break
        width, height = map(int, line.split())
        maxval = int(f.readline().strip())
        data = np.frombuffer(f.read(), dtype=np.uint8)
    img = data.reshape((height, width)).astype(np.float32)
    if maxval != 255:
        img = img * (255.0 / maxval)
    return img


def read_yaml(path):
    import yaml
    with open(path) as f:
        meta = yaml.safe_load(f)
    return meta


def detect_wall_thickness(grid, res, thr=0.65):
    """Measure wall thickness ONLY for wall lines that have free(254) on both
    sides. Excludes map-border connected black blobs (unknown-area frame) so
    large black edges are not counted as thick walls.
    Normal wall ~1-2 px (0.05-0.1 m). Double wall -> two thin runs separated
    by a free gap; thick wall -> single run > 3 px.
    """
    occ = grid < (thr * 255)              # black occupied
    h, w = occ.shape

    # Label connected components of occupied, drop the one touching the border
    from scipy import ndimage
    lab, n = ndimage.label(occ)
    border_labels = set(lab[0, :]) | set(lab[-1, :]) | set(lab[:, 0]) | set(lab[:, -1])
    border_labels.discard(0)
    border_blob = np.isin(lab, list(border_labels))  # border frame blob
    occ_wall = occ & ~border_blob                    # interior wall pixels

    # Measure horizontal run lengths of interior wall pixels (columns where
    # the wall crosses free or unknown). A wall line is typically 1-3 px.
    runs = []
    for row in range(h):
        run = 0
        for col in range(w):
            if occ_wall[row, col]:
                run += 1
            else:
                if run > 0:
                    runs.append(run)
                run = 0
        if run > 0:
            runs.append(run)
    if not runs:
        return None, None, None
    runs = np.array(runs)
    stats = {
        'max_thick_px': int(runs.max()),
        'max_thick_m': round(runs.max() * res, 3),
        'avg_thick_m': round(runs.mean() * res, 3),
        'thick_run_count(>3px=0.15m)': int((runs > 3).sum()),
        'border_blob_px': int(border_blob.sum()),
    }
    return runs, stats, None


def detect_corner_angles(grid, res, thr=0.65):
    """Use probabilistic Hough to find dominant wall segments, cluster by
    angle, and report the typical corner angle between dominant directions.
    """
    try:
        import cv2
    except ImportError:
        return None, 'cv2 not available'
    occ = (grid < (thr * 255)).astype(np.uint8) * 255
    edges = cv2.Canny(occ, 40, 120)
    lines = cv2.HoughLinesP(edges, 1, np.pi / 180, threshold=4,
                            minLineLength=6, maxLineGap=2)
    if lines is None:
        return None, 'no lines detected'
    angles = []
    for l in lines[:, 0]:
        x1, y1, x2, y2 = l
        ang = math.degrees(math.atan2(y2 - y1, x2 - x1))
        ang = ang % 180
        angles.append(ang)
    angles = np.array(angles)
    # Cluster angles (mod 90): dominant directions
    # quantize to nearest 0/90/180 via wrapping on 90
    q = (angles % 90)
    # dominant directions are near 0 or 90 after wrap; find typical corner
    # by looking at spread of angle difference vs 90
    # simply report angle histogram peaks
    hist, _ = np.histogram(angles, bins=180, range=(0, 180))
    peaks = []
    # find top peaks, merge within 5 deg
    peak_angles = np.argsort(hist)[::-1]
    merged = []
    for p in peak_angles:
        if hist[p] < 2:
            continue
        if all(abs((p - m + 90) % 180 - 90) > 8 for m in merged):
            merged.append(int(p))
        if len(merged) >= 3:
            break
    merged.sort()
    # corner angle = difference between two dominant directions (mod 90 => expect ~90)
    corner = None
    if len(merged) >= 2:
        d = (merged[-1] - merged[0]) % 180
        if d > 90:
            d = 180 - d
        corner = d
    return {'dominant_directions_deg': merged,
            'typical_corner_angle_deg': round(corner, 1) if corner is not None else None}, None


def main():
    if len(sys.argv) < 2:
        print(__doc__)
        sys.exit(1)
    prefix = sys.argv[1]
    pgm = prefix + '.pgm'
    yml = prefix + '.yaml'
    if not (os.path.exists(pgm) and os.path.exists(yml)):
        print(f'Error: {pgm} or {yml} not found')
        sys.exit(1)

    img = read_pgm(pgm)
    meta = read_yaml(yml)
    res = meta.get('resolution', 0.05)
    print(f'=== Map: {prefix} ===')
    print(f'Size: {img.shape[1]}x{img.shape[0]} px = '
          f'{img.shape[1]*res:.2f}m x {img.shape[0]*res:.2f}m')
    print(f'Origin: {meta.get("origin")}, resolution {res} m/px')

    # Field size check (1800x3600mm)
    field_w, field_h = 3.6, 1.8
    print(f'\n[Field size] expect ~{field_w}m x {field_h}m '
          f'(+borders ~4.5m x 2.6m)')

    runs, thick, _ = detect_wall_thickness(img, res)
    print('\n[Wall thickness] (problem B)')
    if thick:
        print(f"  max wall: {thick['max_thick_px']}px = {thick['max_thick_m']}m")
        print(f"  avg wall: {thick['avg_thick_m']}m")
        print(f"  thick runs (>3px=0.15m): {thick['thick_run_count(>3px=0.15m)']}")
        print(f"  border blob excluded: {thick['border_blob_px']}px (map frame, not wall)")
        print('  JUDGE: max wall <= 0.12m (<=2px) -> OK, no double wall')
        print('         max wall > 0.15m or thick runs>0 -> possible double wall / problem B')
    else:
        print('  no occupied pixels (map empty?)')

    corner, err = detect_corner_angles(img, res)
    print('\n[Corner angle] (problem A)')
    if err:
        print(f'  {err}')
    elif corner:
        print(f"  dominant wall directions: {corner['dominant_directions_deg']}")
        print(f"  typical corner angle: {corner['typical_corner_angle_deg']} deg")
        print('  JUDGE: 88~92 deg -> OK; deviates -> rotation drift / problem A')
    else:
        print('  no corner detected')

    # Rotation-direction check needs rosbag, see rosbag analysis below.
    print('\n[Note] rotation direction & EKF yaw check -> see rosbag analysis')


if __name__ == '__main__':
    main()
