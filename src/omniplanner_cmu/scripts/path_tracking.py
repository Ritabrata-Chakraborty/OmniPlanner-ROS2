"""Path tracking core (no ROS): joined path, speed profile, velocity command, obstacle braking."""

from dataclasses import dataclass

import numpy as np

STEP_M = 0.1  # spacing of the resampled path
JOIN_M = 0.4  # a new path starting this close to the old end continues it
ON_PATH_M = 0.4  # a single pose this close to the path is only the moving target point
WINDOW_BACK_M, WINDOW_AHEAD_M = 0.5, 1.5  # search range of the closest point
MIN_SPEED_MPS = 0.2
MISSED_M = 0.6  # at the path end: PCI still waits for a waypoint this far back
TURN_RAD = 0.15
TURN_PATH_M = 0.25  # a shorter path is a turn in place
GUARD_ITERATIONS = 10


@dataclass
class Limits:
    """Tuning of the tracker (config.FOLLOWER)."""

    v_max: float = 1.5
    v_up: float = 1.0
    v_down: float = 0.6
    a_along: float = 1.0  # braking towards corners and the path end
    a_lateral: float = 0.8  # cornering
    smooth_m: float = 0.15  # corner rounding (standard deviation along the path)
    lag_s: float = 0.3  # the velocity loop follows this much later
    k_cross: float = 1.5
    v_cross: float = 0.7  # cap of the cross-track correction
    yaw_rate: float = 0.9
    k_yaw: float = 1.5
    # The lowest points within this radius are the ground. The LiDAR sees 45 deg down, so the
    # radius must exceed min_height_m.
    ground_m: float = 1.2
    guard_range_m: float = 4.0
    guard_lag_s: float = 0.5  # velocity loop plus LiDAR delay
    stuck_s: float = 2.0
    stuck_stop_m: float = 0.22
    stop_m: float = 0.32  # distance kept to obstacles (planner box half-width 0.2)
    k_push: float = 1.0  # push-off speed per metre inside stop_m
    a_brake: float = 1.0
    min_height_m: float = 0.45  # no descent when the ground is this close


def wrap(angle):
    """Wrap to [-pi, pi)."""
    return (angle + np.pi) % (2.0 * np.pi) - np.pi


def resample(points: np.ndarray, yaw: np.ndarray, smooth_m: float) -> tuple:
    """Even spacing and rounded corners; the first and last point stay."""
    keep = np.r_[True, np.linalg.norm(np.diff(points, axis=0), axis=1) > 1e-3]
    last_yaw = yaw[-1]

    if np.linalg.norm(np.diff(points, axis=0), axis=1).sum() < TURN_PATH_M:
        return points[-1:], np.array([last_yaw])  # a turn in place

    points, yaw = points[keep], np.unwrap(yaw[keep])

    s = np.r_[0.0, np.cumsum(np.linalg.norm(np.diff(points, axis=0), axis=1))]
    grid = np.linspace(0.0, s[-1], max(2, int(np.ceil(s[-1] / STEP_M)) + 1))
    dense = np.stack([np.interp(grid, s, points[:, k]) for k in range(3)], axis=1)

    half = int(np.ceil(3.0 * smooth_m / STEP_M))
    kernel = np.exp(-0.5 * (np.arange(-half, half + 1) * STEP_M / max(smooth_m, 1e-6)) ** 2)
    kernel /= kernel.sum()
    # Odd reflection keeps the end points fixed.
    lead = 2.0 * dense[0] - dense[np.clip(np.arange(half, 0, -1), 0, len(dense) - 1)]
    tail = 2.0 * dense[-1] - dense[np.clip(len(dense) - 1 - np.arange(1, half + 1), 0, None)]
    padded = np.concatenate([lead, dense, tail])
    out = np.stack([np.convolve(padded[:, k], kernel, "valid") for k in range(3)], axis=1)
    out[0], out[-1] = dense[0], dense[-1]
    return out, np.interp(grid, s, yaw)


class PathTracker:
    """Holds the path being flown and turns the vehicle state into a velocity command."""

    def __init__(self, limits: Limits) -> None:
        self.lim = limits
        self.points = np.empty((0, 3))
        self.yaw = np.empty(0)
        self.s = np.empty(0)
        self.speed = np.empty(0)
        self.index = 0
        self.cross_m = 0.0

    @property
    def has_path(self) -> bool:
        """True once a path or a single target was received."""
        return len(self.points) > 0

    @property
    def is_at_end(self) -> bool:
        """True on the last sample (or without a path)."""
        return self.index >= len(self.points) - 1

    def distance_to_path(self, p: np.ndarray) -> float:
        """Distance of p to the nearest path sample."""
        return float(np.linalg.norm(self.points - p, axis=1).min()) if self.has_path else np.inf

    def on_path(self, points: np.ndarray, yaw: np.ndarray, position: np.ndarray) -> str:
        """Take a received path; returns what was done with it."""
        if len(points) == 1 and self.distance_to_path(points[0]) < ON_PATH_M:
            is_missed = np.linalg.norm(points[0] - self.points[-1]) > MISSED_M
            is_turn = abs(wrap(yaw[0] - self.yaw[-1])) > TURN_RAD

            if not (self.is_at_end and (is_missed or is_turn)):
                return "target"

        if self.has_path and np.linalg.norm(points[0] - self.points[-1]) < JOIN_M:
            rest = self.points[self.index:]
            points = np.concatenate([rest, points])
            yaw = np.concatenate([self.yaw[self.index:], yaw])
            self.set_path(points, yaw)
            return "joined"

        if np.linalg.norm(points[0] - position) > 0.05:
            points = np.concatenate([position[None], points])
            yaw = np.r_[yaw[0], yaw]
        self.set_path(points, yaw)
        return "new"

    def set_path(self, points: np.ndarray, yaw: np.ndarray) -> None:
        """Resample and compute the speed profile (corners, braking, end)."""
        lim = self.lim
        self.points, self.yaw = resample(points, yaw, lim.smooth_m)
        self.index = 0
        step = np.linalg.norm(np.diff(self.points, axis=0), axis=1)
        self.s = np.r_[0.0, np.cumsum(step)]
        speed = np.full(len(self.points), lim.v_max)

        if len(self.points) > 2:
            tangent = np.diff(self.points, axis=0) / np.maximum(step, 1e-9)[:, None]
            turn = np.linalg.norm(np.diff(tangent, axis=0), axis=1)
            curvature = turn / np.maximum(0.5 * (step[1:] + step[:-1]), 1e-6)
            speed[1:-1] = np.minimum(speed[1:-1], np.sqrt(lim.a_lateral
                                                          / np.maximum(curvature, 1e-6)))
        speed[-1] = 0.0
        for i in range(len(speed) - 2, -1, -1):
            speed[i] = min(speed[i], np.sqrt(speed[i + 1] ** 2 + 2.0 * lim.a_along * step[i]))
        self.speed = speed

    def advance(self, p: np.ndarray) -> None:
        """Move the closest-point index forward (a small step back is allowed)."""
        here = self.s[self.index]
        low = np.searchsorted(self.s, here - WINDOW_BACK_M)
        high = np.searchsorted(self.s, here + WINDOW_AHEAD_M, side="right")
        window = self.points[low:high]
        self.index = int(low + np.argmin(np.linalg.norm(window - p, axis=1)))

    def sample(self, s: float) -> tuple:
        """Point, unit tangent and yaw at arc length s."""
        s = float(np.clip(s, 0.0, self.s[-1]))
        point = np.array([np.interp(s, self.s, self.points[:, k]) for k in range(3)])
        i = min(int(np.searchsorted(self.s, s, side="right")) - 1, len(self.s) - 2)
        d = self.points[i + 1] - self.points[i]
        return point, d / max(np.linalg.norm(d), 1e-9), float(np.interp(s, self.s, self.yaw))

    def command(self, p: np.ndarray, yaw: float) -> tuple:
        """World velocity (3,) and yaw rate."""
        lim = self.lim

        if len(self.points) < 2:
            error = self.points[0] - p
            self.cross_m = float(np.linalg.norm(error))
            velocity = lim.k_cross * error
            size = np.linalg.norm(velocity)
            velocity *= min(1.0, lim.v_cross / max(size, 1e-9))
            return self.limit_vertical(velocity), self.yaw_command(self.yaw[0], yaw)

        self.advance(p)
        here = self.s[self.index]
        ahead = here + self.speed[self.index] * lim.lag_s
        speed = min(self.speed[self.index], float(np.interp(ahead, self.s, self.speed)))
        _, tangent, yaw_target = self.sample(ahead)
        _, tangent_here, _ = self.sample(here)
        error = self.points[self.index] - p
        is_end = self.is_at_end

        if not is_end:
            error = error - (error @ tangent_here) * tangent_here

        self.cross_m = float(np.linalg.norm(error))
        rate = self.yaw_command(yaw_target, yaw)
        facing = np.cos(min(abs(wrap(yaw_target - yaw)), np.pi / 2.0))
        speed *= max(0.25, facing) * max(0.3, 1.0 - self.cross_m / 0.8)

        if not is_end:
            speed = max(speed, MIN_SPEED_MPS)

        correction = lim.k_cross * error
        correction *= min(1.0, lim.v_cross / max(np.linalg.norm(correction), 1e-9))
        velocity = (0.0 if is_end else speed) * tangent + correction
        size = np.linalg.norm(velocity)
        velocity *= min(1.0, lim.v_max / max(size, 1e-9))
        return self.limit_vertical(velocity), rate

    def yaw_command(self, target: float, yaw: float) -> float:
        """Saturated P yaw rate."""
        return float(np.clip(self.lim.k_yaw * wrap(target - yaw), -self.lim.yaw_rate,
                             self.lim.yaw_rate))

    def limit_vertical(self, velocity: np.ndarray) -> np.ndarray:
        """Scale the whole vector so that the climb and descent limits hold."""
        cap = self.lim.v_up if velocity[2] > 0 else self.lim.v_down
        return velocity * min(1.0, cap / max(abs(velocity[2]), 1e-9))


def stopping_speed(room_m, lim: Limits):
    """Largest speed that stops within room_m after guard_lag_s of delay."""
    a, lag, room = lim.a_brake, lim.guard_lag_s, np.maximum(room_m, 0.0)
    # The second term keeps the delayed loop from overshooting in the last metre.
    return np.minimum(a * (np.sqrt(lag ** 2 + 2.0 * room / a) - lag), room / (2.0 * lag))


def guard(velocity: np.ndarray, obstacles: np.ndarray, lim: Limits,
          stop_m: float | None = None) -> tuple:
    """Limit a world velocity by obstacles relative to the vehicle (world axes, N x 3).

    Only the part of the motion towards an obstacle is removed, so the vehicle can slide along it
    or back off; closer than stop_m it is pushed away gently.
    """
    velocity = velocity.copy()
    stop_m = lim.stop_m if stop_m is None else stop_m
    is_limited = False
    ground = obstacles[(np.hypot(obstacles[:, 0], obstacles[:, 1]) < lim.ground_m)
                       & (obstacles[:, 2] < 0.0), 2]

    if len(ground):
        room_below = -float(np.percentile(ground, 5)) - lim.min_height_m
        slowest = -stopping_speed(room_below, lim) if room_below > 0.0 else -lim.k_push * room_below
        is_limited = bool(velocity[2] < slowest)
        velocity[2] = max(velocity[2], slowest)

    distance = np.linalg.norm(obstacles, axis=1)
    is_near = (distance > 1e-3) & (distance < stop_m + lim.v_max * lim.guard_lag_s
                                     + 0.5 * lim.v_max ** 2 / lim.a_brake)
    obstacles, distance = obstacles[is_near], distance[is_near]

    if len(obstacles) == 0:
        return velocity, is_limited

    toward = obstacles / distance[:, None]
    room = distance - stop_m
    allowed = stopping_speed(room, lim)
    nearest = int(np.argmin(distance))

    if room[nearest] < 0.0:
        allowed[nearest] = lim.k_push * room[nearest]


    for _ in range(GUARD_ITERATIONS):
        closing = toward @ velocity
        speed = np.linalg.norm(velocity)
        # Points the vehicle would pass farther away than stop_m do not matter.
        miss = distance * np.sqrt(np.maximum(0.0, 1.0 - (closing / max(speed, 1e-9)) ** 2))
        matters = (miss < stop_m) | (room < 0.0)
        excess = np.where(matters, closing - allowed, -np.inf)
        worst = int(np.argmax(excess))

        if excess[worst] <= 1e-3:
            break

        is_limited = True
        velocity -= excess[worst] * toward[worst]

    size = np.linalg.norm(velocity)
    return velocity * min(1.0, lim.v_max / max(size, 1e-9)), is_limited
