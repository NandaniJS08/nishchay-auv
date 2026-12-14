"""Turn YOLO boxes into the mission node's /vision/detections format.

No ROS in this file, so it can be tested on any computer.

Mission format (see the top of mission_node.py):
  {"objects":[{"label":"gate","cam":"front","cx":0.1,"cy":0.0,"w":0.4,"h":0.3,"conf":0.9}, ...]}
  cx, cy : box centre, -1..+1, 0 = image centre, +cx = right, +cy = down
  w, h   : box size as a fraction of the image width / height (0..1)
  labels : gate, drum_blue, drum_red, green_mat, qr_object
"""
import json

import cv2
import numpy as np

# Colour thresholds for the drum check (OpenCV HSV: H 0-180, S and V 0-255).
# Tune these at the pool: underwater, red gets darker and less saturated with distance.
DEFAULT_COLOUR = {
    'blue_h_min': 95,     # blue hue range
    'blue_h_max': 130,
    'red_h_max': 10,      # red wraps around 0: H <= red_h_max OR H >= red_h_min2
    'red_h_min2': 170,
    's_min': 80,          # ignore grey/white/washed-out pixels
    'v_min': 40,          # ignore very dark pixels
    'min_frac': 0.15,     # at least this share of the centre must be blue or red
    'centre_frac': 0.5,   # only look at the middle 50 % of the box (edges are often water)
}


def clamp(v, lo, hi):
    return max(lo, min(hi, v))


def normalise_box(x1, y1, x2, y2, img_w, img_h):
    """Pixel box -> (cx, cy, w, h) in the mission's units."""
    cx = ((x1 + x2) / 2.0) / img_w * 2.0 - 1.0
    cy = ((y1 + y2) / 2.0) / img_h * 2.0 - 1.0
    w = (x2 - x1) / img_w
    h = (y2 - y1) / img_h
    return (clamp(cx, -1.0, 1.0), clamp(cy, -1.0, 1.0),
            clamp(w, 0.0, 1.0), clamp(h, 0.0, 1.0))


def colour_fractions(frame_bgr, x1, y1, x2, y2, p=None):
    """Share of 'blue' and 'red' pixels in the centre part of a box."""
    p = {**DEFAULT_COLOUR, **(p or {})}
    img_h, img_w = frame_bgr.shape[:2]
    bw, bh = x2 - x1, y2 - y1
    m = (1.0 - p['centre_frac']) / 2.0
    cx1 = int(clamp(x1 + m * bw, 0, img_w - 1))
    cx2 = int(clamp(x2 - m * bw, cx1 + 1, img_w))
    cy1 = int(clamp(y1 + m * bh, 0, img_h - 1))
    cy2 = int(clamp(y2 - m * bh, cy1 + 1, img_h))
    crop = frame_bgr[cy1:cy2, cx1:cx2]
    if crop.size == 0:
        return 0.0, 0.0
    hsv = cv2.cvtColor(crop, cv2.COLOR_BGR2HSV)
    h, s, v = hsv[..., 0], hsv[..., 1], hsv[..., 2]
    vivid = (s >= p['s_min']) & (v >= p['v_min'])
    blue = vivid & (h >= p['blue_h_min']) & (h <= p['blue_h_max'])
    red = vivid & ((h <= p['red_h_max']) | (h >= p['red_h_min2']))
    return float(np.mean(blue)), float(np.mean(red))


def drum_colour(frame_bgr, x1, y1, x2, y2, p=None):
    """'blue', 'red' or None (not sure). Uses only the middle of the box."""
    p = {**DEFAULT_COLOUR, **(p or {})}
    blue, red = colour_fractions(frame_bgr, x1, y1, x2, y2, p)
    if max(blue, red) < p['min_frac']:
        return None
    return 'blue' if blue > red else 'red'


def make_object(label, cam, cx, cy, w, h, conf):
    return {'label': label, 'cam': cam,
            'cx': round(cx, 3), 'cy': round(cy, 3),
            'w': round(w, 3), 'h': round(h, 3), 'conf': round(conf, 3)}


def mission_message(objects):
    """List of objects -> the JSON text the mission node parses."""
    return json.dumps({'objects': objects}, separators=(',', ':'))
