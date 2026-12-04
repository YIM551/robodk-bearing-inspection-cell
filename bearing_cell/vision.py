"""Inspect the visible seal of one centered bearing in a calibrated overhead view."""

from math import pi

import cv2
import numpy as np


def decode_frame(image):
    if isinstance(image, (bytes, bytearray, memoryview)):
        image = cv2.imdecode(np.frombuffer(image, np.uint8), cv2.IMREAD_COLOR)
    if image is None or image.ndim != 3 or image.shape[2] not in (3, 4):
        raise ValueError("Expected a BGR frame or an encoded image")
    return np.ascontiguousarray(image[:, :, :3])


def inspect_seal(frame):
    """Use concentric edges to locate the part and blue angular coverage to find its seal.

    The camera is centered on the bearing. Its 60 mm outside diameter should occupy
    40–85% of the shorter sensor dimension. The seal spans radii 18.7–25.4 mm.
    Low-evidence or partially visible rings return UNKNOWN for operator review.
    """
    frame = decode_frame(frame)
    if min(frame.shape[:2]) < 80:
        return {"seal": "UNKNOWN", "reason": "frame too small"}
    scale = 320 / min(frame.shape[:2])
    frame = cv2.resize(frame, None, fx=scale, fy=scale, interpolation=cv2.INTER_AREA)
    height, width = frame.shape[:2]
    gray = cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY)
    if int(gray.max()) - int(gray.min()) < 20:
        return {"seal": "UNKNOWN", "reason": "insufficient contrast"}
    edges = cv2.Canny(cv2.GaussianBlur(gray, (3, 3), 0), 18, 54)
    edges = cv2.dilate(edges, np.ones((3, 3), np.uint8))
    hsv = cv2.cvtColor(frame, cv2.COLOR_BGR2HSV)
    blue = cv2.inRange(hsv, (95, 65, 29), (137, 255, 255))
    angles = np.linspace(0, 2*pi, 144, endpoint=False)
    radius = np.arange(152)[:, None]
    dx, dy = radius * np.cos(angles), radius * np.sin(angles)
    # Allow a few pixels of installation error around the projected jig center.
    best = None
    for ox in (-5, 0, 5):
        for oy in (-5, 0, 5):
            xs = np.rint((width-1)/2 + ox + dx).astype(int)
            ys = np.rint((height-1)/2 + oy + dy).astype(int)
            edge_profile = (edges[ys, xs] != 0).mean(axis=1)
            for outer in range(62, 140):
                inner = int(round(outer * 12.5/30))
                rim = edge_profile[outer-2:outer+3].max()
                bore = edge_profile[inner-2:inner+3].max()
                evidence = min(rim, bore) + 0.1 * (rim + bore)
                if best is None or evidence > best[0]:
                    best = evidence, min(rim, bore), outer, ox, oy
    _, edge_support, outer, ox, oy = best
    xs = np.rint((width-1)/2 + ox + dx).astype(int)
    ys = np.rint((height-1)/2 + oy + dy).astype(int)
    annulus = blue[ys, xs][int(outer*0.64):int(outer*0.83)]
    coverage = float(((annulus != 0).mean(axis=0) >= 0.45).mean())
    if edge_support < 0.34:
        verdict = "UNKNOWN"
    elif coverage >= 0.72:
        verdict = "PRESENT"
    elif coverage <= 0.15:
        verdict = "MISSING"
    else:
        verdict = "UNKNOWN"
    return {"seal": verdict, "edge_support": round(float(edge_support), 3),
            "blue_coverage": round(coverage, 3), "radius_px_at_320": int(outer)}


def demo_frame(sealed):
    """Explicitly synthetic input for offline commissioning without a station camera."""
    frame = np.full((320, 320, 3), (67, 68, 66), np.uint8)
    p = (160, 160)
    cv2.circle(frame, p, 102, (180, 184, 183), -1, cv2.LINE_AA)
    cv2.circle(frame, p, 87, (85, 86, 86), -1, cv2.LINE_AA)
    cv2.circle(frame, p, 85, (210, 85, 25) if sealed else (50, 51, 52), -1, cv2.LINE_AA)
    if not sealed:
        for a in np.linspace(0, 2*pi, 10, endpoint=False):
            c = (int(160+72*np.cos(a)), int(160+72*np.sin(a)))
            cv2.circle(frame, c, 9, (185, 186, 180), -1, cv2.LINE_AA)
    cv2.circle(frame, p, 63, (167, 169, 161), -1, cv2.LINE_AA)
    cv2.circle(frame, p, 42, (56, 60, 58), -1, cv2.LINE_AA)
    return frame
