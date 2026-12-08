"""
Distance helpers.
 - RangeMap : camera range. Object's bbox bottom (y2/H) -> cm on the floor, calibrated by you in the panel.
              Interpolates in 1/distance space (ground-plane perspective is ~linear there).
 - fuse()   : combine camera range with the ultrasonic reading.
"""
from .config import cfg

DEFAULT_POINTS = [[0.55, 70.0], [0.70, 35.0], [0.85, 20.0], [0.95, 12.0]]


class RangeMap:
    def __init__(self):
        self.calibrated = False

    def points(self):
        pts = sorted([list(map(float, p)) for p in cfg["RANGE_POINTS"]])
        return pts or [list(p) for p in DEFAULT_POINTS]

    def cm(self, ratio):
        pts = self.points()
        if len(pts) == 1:
            return pts[0][1]
        xs = [p[0] for p in pts]
        inv = [1.0 / p[1] for p in pts]
        if ratio <= xs[0]:
            return pts[0][1]
        if ratio >= xs[-1]:
            return pts[-1][1]
        for i in range(len(xs) - 1):
            if xs[i] <= ratio <= xs[i + 1]:
                t = (ratio - xs[i]) / max(1e-6, xs[i + 1] - xs[i])
                return 1.0 / (inv[i] + t * (inv[i + 1] - inv[i]))
        return pts[-1][1]

    def note(self, ratio):
        """'>' = object is farther than the farthest calibrated point (distance is only a lower bound),
           '<' = nearer than the nearest calibrated point, '' = inside the calibrated range."""
        pts = self.points()
        if len(pts) < 2:
            return ""
        if ratio < pts[0][0] - 0.005:
            return ">"
        if ratio > pts[-1][0] + 0.005:
            return "<"
        return ""

    def ratio_for(self, cm):
        """Inverse: which y2/H corresponds to this distance (used to draw the pick line)."""
        pts = self.points()
        if len(pts) == 1:
            return pts[0][0]
        v = 1.0 / max(1.0, float(cm))
        xs = [p[0] for p in pts]
        inv = [1.0 / p[1] for p in pts]
        if v <= inv[0]:
            return xs[0]
        if v >= inv[-1]:
            return xs[-1]
        for i in range(len(xs) - 1):
            if inv[i] <= v <= inv[i + 1]:
                t = (v - inv[i]) / max(1e-9, inv[i + 1] - inv[i])
                return xs[i] + t * (xs[i + 1] - xs[i])
        return xs[-1]

    def record(self, ratio, cm):
        pts = [p for p in self.points() if abs(p[0] - ratio) > 0.02 and abs(p[1] - cm) > 1.0]
        if not self.calibrated:           # first recorded point replaces the placeholder table
            pts = []
        pts.append([round(ratio, 3), float(cm)])
        cfg["RANGE_POINTS"] = sorted(pts)
        self.calibrated = True
        return cfg["RANGE_POINTS"]

    def reset(self):
        cfg["RANGE_POINTS"] = [list(p) for p in DEFAULT_POINTS]
        self.calibrated = False
        return cfg["RANGE_POINTS"]


range_map = RangeMap()


def fuse(cam_cm, us_cm):
    """
    returns (distance_cm, source, flag)
      agree   : ultrasonic ~ camera            -> trust ultrasonic (accurate)
      blocked : ultrasonic much NEARER         -> something is in front of the target (obstacle)
      us_far  : ultrasonic much FARTHER        -> beam misses the target (flat/low/soft) -> use camera
      camonly : no ultrasonic echo             -> use camera
    """
    if us_cm is None:
        return cam_cm, "camera", "camonly"
    tol = max(cfg["AGREE_ABS_CM"], cfg["AGREE_PCT"] * cam_cm)
    diff = us_cm - cam_cm
    if abs(diff) <= tol:
        return us_cm, "ultrasonic", "agree"
    if diff < 0:
        return us_cm, "ultrasonic", "blocked"
    return cam_cm, "camera", "us_far"
