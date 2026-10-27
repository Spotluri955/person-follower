# targeting.py
# Pick which detected person to follow. Pure function, no camera needed.
#
# Rule: if we were following someone, stick with the box whose center is
# closest to where they were (so a second person walking past doesn't steal
# the robot). Otherwise take the biggest box (probably the closest person).


def pick_target(boxes, frame_w, frame_h, last_cx=None, max_jump=0.4):
    """boxes: list of (x0, y0, x1, y1, conf) in pixels.
    Returns (cx, area, conf) with cx in [-1, 1] and area in [0, 1], or None."""
    if not boxes:
        return None

    def norm(b):
        x0, y0, x1, y1, conf = b
        cx = ((x0 + x1) / 2) / frame_w * 2 - 1
        area = (x1 - x0) * (y1 - y0) / (frame_w * frame_h)
        return cx, area, conf

    cands = [norm(b) for b in boxes]
    if last_cx is not None:
        near = min(cands, key=lambda c: abs(c[0] - last_cx))
        if abs(near[0] - last_cx) <= max_jump:
            return near
    return max(cands, key=lambda c: c[1])
