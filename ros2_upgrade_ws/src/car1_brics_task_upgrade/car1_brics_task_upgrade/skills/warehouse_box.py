"""Measure the inner edges of the second warehouse box from RGB-D and arm TF."""

import math
from dataclasses import dataclass

import cv2
import numpy as np


@dataclass(frozen=True)
class BoxBounds:
    near: float
    far: float
    right: float
    left: float

    @property
    def center(self):
        return (self.near + self.far) / 2, (self.right + self.left) / 2

    def contains(self, x, y, margin):
        return (self.near + margin <= x <= self.far - margin
                and self.right + margin <= y <= self.left - margin)


def find_box(bgr, depth, intrinsics, translation, quaternion, wall, view):
    """Find tape edges close to the expected B frame, using its measured size
    only for edges outside the two closer camera views.
    """
    fx, fy, cx, cy = (intrinsics[k] for k in ('fx', 'fy', 'cx', 'cy'))
    h, w = depth.shape
    if bgr.shape[:2] != (h, w) or min(fx, fy) <= 0 or min(h, w) < 160:
        return None
    t = np.asarray(translation)
    q = np.asarray(quaternion[:3])
    qw = quaternion[3]

    def rotate(points, scalar):
        cross = np.cross(q, points)
        return points + 2 * (scalar * cross + np.cross(q, cross))

    def rays(pixels):
        u, v = pixels.T
        return rotate(np.column_stack(((u-cx)/fx, (v-cy)/fy, np.ones(len(u)))), qw)

    v, u = np.mgrid[50:h-45:5, w//5:7*w//8:5]
    distances = depth[v, u].ravel() * .001
    points = t + rays(np.column_stack((u.ravel(), v.ravel()))) * distances[:, None]
    mask = ((distances > .10) & (distances < 1.35)
            & (np.abs(points[:, 2]) < .085) & (points[:, 0] > .17))
    floor = points[mask]
    if len(floor) < 120:
        return None
    matrix = np.column_stack((floor[:, :2], np.ones(len(floor))))
    model = np.linalg.lstsq(matrix, floor[:, 2], rcond=None)[0]
    keep = np.abs(matrix @ model - floor[:, 2]) < .017
    if np.count_nonzero(keep) < 120:
        return None
    a, b, c = np.linalg.lstsq(matrix[keep], floor[keep, 2], rcond=None)[0]
    if abs(a) > .23 or abs(b) > .09:
        return None

    gray = cv2.GaussianBlur(cv2.cvtColor(bgr, cv2.COLOR_BGR2GRAY), (5, 5), 0)
    lab = cv2.cvtColor(bgr, cv2.COLOR_BGR2LAB)
    segments = cv2.HoughLinesP(cv2.Canny(gray, 30, 85), 1, math.pi/360, 31,
                              minLineLength=58, maxLineGap=12)
    if segments is None:
        return None

    def tape_score(midpoints, axis, outward, far):
        offsets = np.zeros(2)
        offsets[axis] = outward * .007
        xy = np.concatenate((midpoints + offsets, midpoints - offsets))
        xyz = np.column_stack((xy, a*xy[:, 0] + b*xy[:, 1] + c))
        camera = rotate(xyz-t, -qw)
        if np.any(camera[:, 2] <= 0):
            return -math.inf
        x = np.rint(camera[:, 0]/camera[:, 2]*fx+cx).astype(int)
        y = np.rint(camera[:, 1]/camera[:, 2]*fy+cy).astype(int)
        if np.any((x < 0) | (x >= w) | (y < 0) | (y >= h)):
            return -math.inf
        outside, inside = np.split(lab[y, x].astype(float), 2)
        light = outside[:, 0] - inside[:, 0]
        # The far strip is shaded by the warehouse wall. Its blue-yellow
        # contrast is stronger than its brightness contrast in the recordings.
        return float(np.median(light + (2 if far else .5) * (inside[:, 2] - outside[:, 2])))

    candidates = {edge: [] for edge in ('far', 'near', 'left', 'right')}
    for segment in segments[:, 0]:
        uv = segment.reshape(2, 2)
        if np.min(uv[:, 0]) < 9 or np.max(uv[:, 0]) >= w-7 or np.min(uv[:, 1]) < 12:
            continue
        ray = rays(uv)
        divisor = ray[:, 2] - a*ray[:, 0] - b*ray[:, 1]
        if np.any(divisor > -.10):
            continue
        xy = (t + ray * ((a*t[0]+b*t[1]+c-t[2])/divisor)[:, None])[:, :2]
        dx, dy = np.abs(xy[1] - xy[0])
        x, y = midpoint = xy.mean(axis=0)
        if dx < .23*dy and abs(y) < .19:
            if wall-.065 < x < wall+.004:
                edge, axis, sign = 'far', 0, 1
            elif wall-.36 < x < wall-.23:
                if np.max(uv[:, 1]) >= h - 12:
                    continue
                edge, axis, sign = 'near', 0, -1
            else:
                continue
        elif dy < .23*dx and wall-.30 < x < wall-.045 and .045 < abs(y) < .24:
            edge, axis, sign = ('left', 1, 1) if y > 0 else ('right', 1, -1)
        else:
            continue
        if max(dx, dy) < (.062 if view == "wide" else .038):
            continue
        score = tape_score(xy[0]+np.linspace(.17, .83, 7)[:, None]*(xy[1]-xy[0]),
                           axis, sign, edge == 'far')
        if score >= (2 if edge == 'far' else 12):
            candidates[edge].append((score + 20*max(dx, dy), float(midpoint[axis])))

    required = {'wide': ('far', 'near', 'left', 'right'),
                'middle': ('far', 'near', 'left'),
                'close': ('far', 'left')}[view]
    if any(not candidates[key] for key in required):
        return None
    far, left = (max(candidates[key])[1] for key in ('far', 'left'))
    near = max(candidates['near'])[1] if 'near' in required else far-.275
    right = max(candidates['right'])[1] if 'right' in required else left-.275
    if not (.22 < far-near < .34 and .22 < left-right < .34):
        return None
    return BoxBounds(near, far, right, left)
