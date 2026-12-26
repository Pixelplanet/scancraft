"""Printed patch on the public usb-pop4-v1 die. Counts matches, never estimates a pose.
Run with Python, numpy and opencv-python-headless. Argument is the dataset root.
"""

import struct
import sys
from pathlib import Path

import cv2 as cv
import numpy as np


def frames(path):
    with path.open("rb") as stream:
        while header := stream.read(8):
            magic, n = struct.unpack("<II", header)
            assert magic == 0x11223344 and n == 9 + 2 * 1280 * 1024
            # This particular set uses uncompressed QuickLZ with the long header.
            raw = stream.read(n)
            assert raw[0] == 2 and raw[9:13] == b"abcd"
            yield struct.unpack_from("<I", raw, 29)[0], np.frombuffer(
                raw, np.uint8, offset=9
            ).reshape(2, 1024, 1280)


def cameras(path):
    f = cv.FileStorage(str(path), cv.FILE_STORAGE_READ)
    k, d, k2, d2, rot, t = (
        f.getNode(key).mat()
        for key in ("cameraMatrixL", "distCoeffL", "cameraMatrixR",
                    "distCoeffR", "steroRotation", "steroTranslation")
    )
    f.release()
    r, r2, p, p2, *_ = cv.stereoRectify(k, d, k2, d2, (1280, 1024), rot, t)
    return (k, d, r, p), (k2, d2, r2, p2)


def features(image, box, camera, cutoff, gain):
    x, y, w, h = box
    crop = image[y:y+h, x:x+w]
    hot = (crop >= cutoff).astype(np.uint8)
    keep = 1 - cv.dilate(hot, np.ones((13, 13), np.uint8))
    # Simple contrast stretch. Keep the same hot-pixel exclusion in the raw control.
    grey = crop if gain == 1 else np.clip((crop.astype(float) - 14) * gain, 0, 255).astype(np.uint8)
    keys, desc = cv.SIFT_create().detectAndCompute(grey, keep)
    if not keys:
        return np.empty((0, 2)), None
    uv = np.array([q.pt for q in keys]) + [x, y]
    k, d, r, p = camera
    return cv.undistortPoints(uv, k, d, R=r, P=p).reshape(-1, 2), desc


def matches(a, b, stereo=False):
    if min(len(a[0]), len(b[0])) < 2:
        return {}

    def best(s, t):
        pairs = cv.BFMatcher().knnMatch(s, t, k=2)
        return {m.queryIdx: m.trainIdx for m, n in pairs if m.distance < .8 * n.distance}

    reverse = best(b[1], a[1])
    return {i: j for i, j in best(a[1], b[1]).items() if reverse.get(j) == i
            and (not stereo or abs(a[0][i, 1] - b[0][j, 1]) <= 2)}


def measure(path, boxes, cutoff, gain):
    cams = cameras(path / "calibration/camparam_blue/camparam.yaml")
    stamps, samples = [], []
    for i, (stamp, pair) in enumerate(frames(path / "raw.bin")):
        stamps.append(stamp)
        if i in range(120, 231, 10):
            lft, rgt = (features(im, box, cam, cutoff, gain)
                        for im, box, cam in zip(pair, boxes, cams))
            samples.append((lft, rgt, matches(lft, rgt, stereo=True)))
    assert len(samples) == 12
    rows = []
    for (a, b, ab), (c, d, cd) in zip(samples, samples[1:]):
        ac, bd = matches(a, c), matches(b, d)
        # Multiple SIFT orientations at the same point should count only once.
        cycle = {tuple(np.rint(a[0][i])) for i, j in ab.items()
                 if i in ac and j in bd and cd.get(ac[i]) == bd[j]}
        rows.append([len(a[0]), len(b[0]), len(ac), len(bd), len(ab), len(cycle)])
    print(path.parent.name, gain, len(stamps), np.median(np.diff(stamps)), "ms")
    print("median L R L-time R-time stereo cycles", np.median(rows, axis=0))
    print("cycles", [row[-1] for row in rows])


if __name__ == "__main__":
    cv.setNumThreads(1)
    root = Path(sys.argv[1])
    for g in (1, 6):
        measure(root / "cross-marker/pass-2", [(620, 180, 180, 155), (350, 205, 170, 145)], 80, g)
    for g in (1, 12):
        measure(root / "single-marker/pass-2", [(730, 170, 184, 145), (475, 184, 170, 146)], 45, g)
