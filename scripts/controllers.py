"""
Controllers used by the CARLA scripts. No CARLA import here, so they can be
tested offline on a kinematic bicycle model (see bicycle_test.py).

* PID          - longitudinal (throttle / brake) speed control
* PurePursuit  - lateral (steering) path tracking
"""
import math


class PID:
    def __init__(self, kp, ki, kd, out_min=-1.0, out_max=1.0):
        self.kp, self.ki, self.kd = kp, ki, kd
        self.out_min, self.out_max = out_min, out_max
        self.integral = 0.0
        self.prev_err = None

    def step(self, error, dt):
        d = 0.0 if self.prev_err is None else (error - self.prev_err) / dt
        self.prev_err = error
        out = self.kp * error + self.ki * (self.integral + error * dt) + self.kd * d
        # anti-windup: only integrate while the output is not saturated
        if self.out_min < out < self.out_max:
            self.integral += error * dt
        return max(self.out_min, min(self.out_max, out))


class PurePursuit:
    """Steer towards a point on the path `lookahead` metres ahead.

    delta = atan(2 L sin(alpha) / Ld), alpha = angle to the target point
    in the vehicle frame, L = wheelbase, Ld = look-ahead distance.
    """

    def __init__(self, wheelbase=2.9, k_ld=0.6, ld_min=4.0, max_steer=math.radians(35)):
        self.L, self.k_ld, self.ld_min, self.max_steer = wheelbase, k_ld, ld_min, max_steer

    def target_index(self, path, x, y, speed, start=0):
        ld = max(self.ld_min, self.k_ld * speed)
        # nearest point first, then walk forward until we are ld away
        best, best_d = start, float("inf")
        for i in range(start, min(start + 50, len(path))):
            d = math.hypot(path[i][0] - x, path[i][1] - y)
            if d < best_d:
                best, best_d = i, d
        i = best
        while i < len(path) - 1 and math.hypot(path[i][0] - x, path[i][1] - y) < ld:
            i += 1
        return best, i, ld

    def steer(self, path, x, y, yaw, speed, start=0):
        """Returns (steer angle [rad], index of nearest point, cross-track error [m])."""
        near, tgt, ld = self.target_index(path, x, y, speed, start)
        tx, ty = path[tgt][0], path[tgt][1]
        alpha = math.atan2(ty - y, tx - x) - yaw
        alpha = math.atan2(math.sin(alpha), math.cos(alpha))
        delta = math.atan2(2.0 * self.L * math.sin(alpha), ld)
        delta = max(-self.max_steer, min(self.max_steer, delta))
        # signed cross-track error to the nearest path point
        nx, ny = path[near][0], path[near][1]
        j = min(near + 1, len(path) - 1)
        hx, hy = path[j][0] - nx, path[j][1] - ny
        norm = math.hypot(hx, hy) or 1.0
        cte = ((x - nx) * hy - (y - ny) * hx) / norm
        return delta, near, cte
