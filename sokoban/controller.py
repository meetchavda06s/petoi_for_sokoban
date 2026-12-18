"""Walking control as a simple visual servo (Thomson & Baltes, 2002): every cycle the
next command is chosen from the latest camera pose, never from dead reckoning.

Commands are abstract names ("forward", "turn_left", ...) mapped to OpenCat tokens by
the Petoi driver through config.commands.
"""
import math

from .vision import wrap


class PathFollower:
    def __init__(self, cfg, mirrored=False):
        c = cfg.control
        self.turn_th = math.radians(c.turn_threshold_deg)
        self.slow_r = c.slow_radius
        self.wp_tol = c.waypoint_tol
        self.goal_tol = c.goal_tol
        # In a mirrored arena frame a physical left turn is clockwise in arena coordinates.
        self.flip = bool(mirrored) ^ bool(c.invert_turn)
        self.path = []
        self.idx = 1
        self.turning = False

    def set_path(self, path):
        self.path = list(path)
        self.idx = 1 if len(self.path) > 1 else 0
        self.turning = False

    def turn_cmd(self, err):
        left = err > 0
        if self.flip:
            left = not left
        return "turn_left" if left else "turn_right"

    def step(self, pose, can_skip=None):
        """Returns (command, arrived). command in forward|slow_forward|turn_left|turn_right|stop."""
        if not self.path:
            return "stop", True
        goal = self.path[-1]
        if math.dist((pose.x, pose.y), goal) < self.goal_tol:
            return "stop", True
        while self.idx < len(self.path) - 1 and math.dist((pose.x, pose.y), self.path[self.idx]) < self.wp_tol:
            if can_skip is not None and not can_skip((pose.x, pose.y), self.path[self.idx + 1]):
                break
            self.idx += 1
        wx, wy = self.path[self.idx]
        err = wrap(math.atan2(wy - pose.y, wx - pose.x) - pose.theta)
        # hysteresis: start turning above the threshold, keep turning until half of it
        if self.turning:
            self.turning = abs(err) > self.turn_th * 0.5
        else:
            self.turning = abs(err) > self.turn_th
        if self.turning:
            return self.turn_cmd(err), False
        if math.dist((pose.x, pose.y), goal) < self.slow_r:
            return "slow_forward", False
        return "forward", False


def heading_error_to(pose, xy):
    return wrap(math.atan2(xy[1] - pose.y, xy[0] - pose.x) - pose.theta)


def motion_direction(cmd, pose):
    """Unit vector of the translation a command causes (None for pure turns / stop)."""
    if cmd in ("forward", "slow_forward"):
        return math.cos(pose.theta), math.sin(pose.theta)
    if cmd == "backward":
        return -math.cos(pose.theta), -math.sin(pose.theta)
    return None
