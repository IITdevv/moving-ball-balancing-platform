"""P1 optional automated tracker: ball-centre translation x(t) and marker rotation phi(t) from side video.

Hybrid workflow (protocols/P1_friction_slip_onset.md §4a):
1. Track the pilot clips manually first (scale, frame timing, centre, marker unwrapping, signs).
2. Use this tracker for the full sweep only if it agrees with the manual pilot tracks.
3. Cross-check a sample of runs against manual tracks.
Raw videos are never modified.

Video decoding: OpenCV if installed in the PROTOTYPE environment (optional; see
prototype/requirements-tracking.txt), otherwise ffmpeg via a pipe. The tracking itself uses numpy/scipy
and is tested on SYNTHETIC frames only (tools/test_tools.py).

Method per frame:
- ball = largest connected blob inside the ROI whose brightness lies in [ball_lo, ball_hi]; centre =
  blob centroid;
- markers = pixels within marker_tol (RGB distance) of marker_rgb and inside 0.95 ball radius; each
  blob gives an angle about the centre; the one continuing the unwrapped angle is kept (two dots
  90 deg apart may alternate visibility; the 90 deg offset is removed);
- x = (centre - centre_0) . track_axis / px_per_m;
- phi = phi_sign * unwrapped marker angle (image y points down, so the raw angle is measured
  clockwise-positive on screen; the sign is fixed in the pilot so that rolling gives x ~ r phi).
Output columns match templates/p1_track.csv: t_s, x_m, phi_rad (+ quality columns).
"""
import json
import shutil
import subprocess
import sys
from dataclasses import dataclass, field, asdict
from pathlib import Path

import numpy as np
import pandas as pd
from scipy import ndimage


@dataclass
class TrackParams:
    fps: float                                   # measured frame rate (from the timing LED / clock check)
    px_per_m: float                              # from the ruler in the ball-centre plane
    roi: tuple = None                            # (y0, y1, x0, x1) or None = full frame
    ball_lo: float = 0.0                         # grey-level window of the ball (0-255)
    ball_hi: float = 90.0
    marker_rgb: tuple = (220, 30, 30)
    marker_tol: float = 60.0
    track_axis: tuple = (1.0, 0.0)               # image direction of +x (down-slope), (dx, dy)
    phi_sign: int = +1
    n_markers: int = 2                           # dots 90 deg apart on one great circle
    extra: dict = field(default_factory=dict)


def read_frames(path):
    """Yield RGB frames (H, W, 3) uint8."""
    try:
        import cv2  # optional, prototype environment only
        cap = cv2.VideoCapture(str(path))
        while True:
            ok, f = cap.read()
            if not ok:
                break
            yield f[:, :, ::-1]
        return
    except ImportError:
        pass
    if shutil.which("ffprobe") is None:
        raise RuntimeError("neither OpenCV nor ffmpeg available")
    info = json.loads(subprocess.run(["ffprobe", "-v", "error", "-select_streams", "v:0", "-show_entries",
                                      "stream=width,height", "-of", "json", str(path)], capture_output=True, text=True).stdout)
    w, h = info["streams"][0]["width"], info["streams"][0]["height"]
    p = subprocess.Popen(["ffmpeg", "-v", "error", "-i", str(path), "-f", "rawvideo", "-pix_fmt", "rgb24", "-"], stdout=subprocess.PIPE)
    n = w * h * 3
    while True:
        buf = p.stdout.read(n)
        if len(buf) < n:
            break
        yield np.frombuffer(buf, np.uint8).reshape(h, w, 3)
    p.wait()


def _ball(frame, P):
    img = frame if P.roi is None else frame[P.roi[0]:P.roi[1], P.roi[2]:P.roi[3]]
    grey = img.mean(axis=2)
    mask = (grey >= P.ball_lo) & (grey <= P.ball_hi)
    lab, n = ndimage.label(mask)
    if n == 0:
        return None
    sizes = ndimage.sum(mask, lab, range(1, n + 1))
    k = int(np.argmax(sizes)) + 1
    cy, cx = ndimage.center_of_mass(mask, lab, k)
    r = float(np.sqrt(sizes[k - 1] / np.pi))
    oy, ox = (P.roi[0], P.roi[2]) if P.roi is not None else (0, 0)
    return cx + ox, cy + oy, r


def _marker_angles(frame, P, cx, cy, r):
    d = np.linalg.norm(frame.astype(float) - np.array(P.marker_rgb, float), axis=2)
    yy, xx = np.mgrid[0:frame.shape[0], 0:frame.shape[1]]
    mask = (d <= P.marker_tol) & ((xx - cx) ** 2 + (yy - cy) ** 2 <= (0.95 * r) ** 2)
    lab, n = ndimage.label(mask)
    out = []
    for k in range(1, n + 1):
        my, mx = ndimage.center_of_mass(mask, lab, k)
        out.append(np.arctan2(my - cy, mx - cx))            # screen-clockwise positive (y down)
    return out


def track(frames, P):
    rows, phi_prev, c0, offset = [], None, None, 0.0
    ax = np.asarray(P.track_axis, float)
    ax = ax / np.linalg.norm(ax)
    step = 2 * np.pi / (4 if P.n_markers == 2 else 1)       # dot spacing ambiguity (90 deg for two dots)
    for i, f in enumerate(frames):
        b = _ball(f, P)
        if b is None:
            rows.append(dict(t_s=i / P.fps, x_m=np.nan, phi_rad=np.nan, ball_ok=False, marker_ok=False))
            continue
        cx, cy, r = b
        if c0 is None:
            c0 = np.array([cx, cy])
        x = float((np.array([cx, cy]) - c0) @ ax) / P.px_per_m
        angs = _marker_angles(f, P, cx, cy, r)
        phi = np.nan
        if angs:
            if phi_prev is None:
                phi = angs[0]
            else:
                # candidate unwrapped angles for every visible dot and every dot offset; keep the closest
                cands = [a + offset + k * step + 2 * np.pi * m for a in angs for k in range(-1, 2) for m in range(-2, 3)]
                phi = min(cands, key=lambda c: abs(c - phi_prev))
            phi_prev = phi
        rows.append(dict(t_s=i / P.fps, x_m=x, phi_rad=P.phi_sign * phi if np.isfinite(phi) else np.nan,
                         ball_ok=True, marker_ok=bool(angs), ball_r_px=r))
    return pd.DataFrame(rows)


def main():
    video, params_json = Path(sys.argv[1]), Path(sys.argv[2])
    P = TrackParams(**json.loads(params_json.read_text()))
    df = track(read_frames(video), P)
    out = video.with_suffix(".track.csv")
    df.to_csv(out, index=False, float_format="%.7g")
    print(f"{len(df)} frames, ball found {df.ball_ok.mean():.1%}, marker found {df.marker_ok.mean():.1%} -> {out}")
    print("params:", asdict(P))


if __name__ == "__main__":
    main()
