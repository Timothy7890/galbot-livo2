"""Pure final pose controller; body-frame velocity only, no robot I/O."""
import math

POSITION_TOL = 0.08
YAW_TOL = math.radians(7)
SETTLE_TIME = 0.5
TIMEOUT = 30.0
MAX_V = 0.12
MAX_W = 0.3


def wrap(a):
    return (a + math.pi) % (2 * math.pi) - math.pi


class FinalPose:
    def __init__(self):
        self.reset()

    def reset(self):
        self.started = None
        self.settled = None
        self.aligned = False

    def step(self, pose, target, now, vmax, wmax):
        if self.started is None:
            self.started = now
        dx, dy = target[0] - pose[0], target[1] - pose[1]
        dist = math.hypot(dx, dy)
        err = wrap(target[2] - pose[2])
        if dist <= POSITION_TOL and abs(err) <= YAW_TOL:
            if self.settled is None:
                self.settled = now
            return ('arrived' if now - self.settled >= SETTLE_TIME else 'settling'), (0., 0., 0.)
        self.settled = None
        if now - self.started >= TIMEOUT:
            return 'timeout', (0., 0., 0.)
        if abs(err) <= YAW_TOL:
            self.aligned = True
        elif abs(err) > 2 * YAW_TOL:
            self.aligned = False
        cap = min(MAX_W, wmax)
        w = max(-cap, min(cap, 1.5 * err))
        if not self.aligned:
            return 'turn', (0., 0., w)
        # Maintain the chosen heading, do not face the displacement vector.
        c, s = math.cos(pose[2]), math.sin(pose[2])
        v = min(MAX_V, vmax, 0.6 * dist) if dist > POSITION_TOL else 0.
        scale = v / max(dist, 1e-12)
        return 'shift', ((c * dx + s * dy) * scale,
                         (-s * dx + c * dy) * scale, w)
