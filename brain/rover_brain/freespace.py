"""Cheap monocular free-space estimate: how far does floor-like surface extend ahead, per column?

Assumes the patch right in front of the bumper (bottom centre of the image) is floor, then looks for pixels
that resemble it (Lab colour distance) and have no strong edges. For each image column it measures how far
up from the bottom that floor runs unbroken, and reports a low percentile per third (left / centre / right).
Known blind spots: an obstacle already touching the bumper (it becomes the "floor" reference), patterned floors.
A distance sensor on the car (later) covers what this misses.
"""
import cv2
import numpy as np

W, H = 160, 120
ROI_TOP = 0.45          # only look at the lower 55 % of the image


def estimate(bgr: np.ndarray, dets=(), debug: bool = False):
    small = cv2.resize(bgr, (W, H), interpolation=cv2.INTER_AREA)
    lab = cv2.cvtColor(cv2.GaussianBlur(small, (5, 5), 0), cv2.COLOR_BGR2LAB).astype(np.float32)
    ref = lab[int(H * 0.88):, int(W * 0.40):int(W * 0.60)].reshape(-1, 3)
    mean, std = ref.mean(0), ref.std(0)
    d = lab - mean
    dist = np.sqrt(0.5 * d[..., 0] ** 2 + d[..., 1] ** 2 + d[..., 2] ** 2)
    thresh = 14.0 + 1.5 * float(std.mean())
    floor = dist < thresh

    gray = cv2.cvtColor(small, cv2.COLOR_BGR2GRAY)
    edges = cv2.dilate(cv2.Canny(gray, 60, 140), np.ones((3, 3), np.uint8))
    floor &= edges == 0
    for det in dets:   # detected objects are never floor
        _, _, x1, y1, x2, y2 = det
        floor[int(y1 * H):int(np.ceil(y2 * H)), int(x1 * W):int(np.ceil(x2 * W))] = False

    floor = cv2.blur(floor.astype(np.float32), (5, 5)) > 0.5
    top = int(H * ROI_TOP)
    roi = floor[top:][::-1]                           # bottom row first
    run = np.cumprod(roi, axis=0).sum(axis=0) / roi.shape[0]   # unbroken floor fraction per column
    thirds = np.array_split(run, 3)
    free = tuple(float(np.percentile(t, 25)) for t in thirds)
    if debug:
        return free, floor
    return free
