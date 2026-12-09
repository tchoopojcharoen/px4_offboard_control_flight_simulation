"""
Attitude and height from the raw gyro, accelerometer and barometer.

Used by baro_hover with estimator:=raw instead of PX4's EKF.

Attitude: on the ground, at rest, the accelerometer gives roll and pitch and
the mean gyro reading gives the gyro bias. In flight the attitude is the
integral of the bias-corrected gyro only. The accelerometer is not used for
attitude in flight, because in steady flight it reads thrust along the body
axis whatever the tilt. The attitude error therefore grows only with the
error in the gyro bias. Yaw starts at 0 (heading at takeoff).

Height: a third-order complementary filter of the barometer and the vertical
acceleration (body accelerometer rotated by the attitude, plus gravity). It
estimates height, climb rate and a vertical accelerometer bias. omega sets
the crossover: below it the barometer dominates, above it the accelerometer.

Frames follow PX4: body FRD, world NED. Quaternions are [w, x, y, z].
"""

import math


def quat_mul(a, b):
    aw, ax, ay, az = a
    bw, bx, by, bz = b
    return [aw * bw - ax * bx - ay * by - az * bz,
            aw * bx + ax * bw + ay * bz - az * by,
            aw * by - ax * bz + ay * bw + az * bx,
            aw * bz + ax * by - ay * bx + az * bw]


def quat_conj(q):
    return [q[0], -q[1], -q[2], -q[3]]


def quat_normalize(q):
    n = math.sqrt(sum(c * c for c in q))
    return [c / n for c in q]


def quat_rotate(q, v):
    """Rotate vector v from body to world by q."""
    p = quat_mul(quat_mul(q, [0.0, v[0], v[1], v[2]]), quat_conj(q))
    return p[1:]


def quat_from_euler(roll, pitch, yaw):
    """Return [w, x, y, z] for a ZYX rotation (yaw, then pitch, then roll)."""
    cr, sr = math.cos(0.5 * roll), math.sin(0.5 * roll)
    cp, sp = math.cos(0.5 * pitch), math.sin(0.5 * pitch)
    cy, sy = math.cos(0.5 * yaw), math.sin(0.5 * yaw)
    return [cr * cp * cy + sr * sp * sy,
            sr * cp * cy - cr * sp * sy,
            cr * sp * cy + sr * cp * sy,
            cr * cp * sy - sr * sp * cy]


def quat_to_euler(q):
    w, x, y, z = q
    roll = math.atan2(2 * (w * x + y * z), 1 - 2 * (x * x + y * y))
    pitch = math.asin(max(-1.0, min(1.0, 2 * (w * y - z * x))))
    yaw = math.atan2(2 * (w * z + x * y), 1 - 2 * (y * y + z * z))
    return roll, pitch, yaw


class RawEstimator:

    def __init__(self, omega: float = 1.0, max_gap: float = 0.05):
        self.k1 = 3.0 * omega
        self.k2 = 3.0 * omega ** 2
        self.k3 = omega ** 3
        self.max_gap = max_gap
        self.reset_ground()
        self.started = False
        self.q = [1.0, 0.0, 0.0, 0.0]
        self.gyro_bias = [0.0, 0.0, 0.0]
        self.g = 9.80665
        self.h = 0.0          # m, up, above the start
        self.v = 0.0          # m/s, up
        self.b = 0.0          # m/s^2, vertical accelerometer bias, up
        self.baro0 = None
        self.baro_h = None    # latest barometer height above the start
        self.last_us = None

    # Ground calibration -------------------------------------------------

    def reset_ground(self):
        self.n = 0
        self.gyro_sum = [0.0, 0.0, 0.0]
        self.acc_sum = [0.0, 0.0, 0.0]
        self.baro_sum = 0.0
        self.baro_n = 0

    def add_ground_imu(self, gyro, accel):
        self.n += 1
        for i in range(3):
            self.gyro_sum[i] += gyro[i]
            self.acc_sum[i] += accel[i]

    def add_ground_baro(self, alt):
        self.baro_sum += alt
        self.baro_n += 1

    def ground_ready(self) -> bool:
        return self.n >= 50 and self.baro_n >= 5

    def start(self, level_roll: float = 0.0, level_pitch: float = 0.0):
        """
        Set the attitude, gyro bias and height reference from the ground samples.

        level_roll and level_pitch (rad) are what the accelerometer reports
        when the vehicle is truly level. An accelerometer offset of 0.035 m/s^2
        reads as 0.2 deg of tilt and is otherwise held as level for the whole
        flight, which makes the vehicle drift.
        """
        a = [c / self.n for c in self.acc_sum]
        self.gyro_bias = [c / self.n for c in self.gyro_sum]
        # At rest the accelerometer reads the floor's push: -g along world down.
        self.g = math.sqrt(sum(c * c for c in a))
        roll = math.atan2(-a[1], -a[2])
        pitch = math.atan2(a[0], math.sqrt(a[1] ** 2 + a[2] ** 2))
        self.q = quat_from_euler(roll - level_roll, pitch - level_pitch, 0.0)
        self.baro0 = self.baro_sum / self.baro_n
        self.baro_h = 0.0
        self.h = 0.0
        self.v = 0.0
        self.b = 0.0
        self.last_us = None
        self.started = True

    # Flight -------------------------------------------------------------

    def update_imu(self, t_us: int, gyro, accel):
        if not self.started:
            return
        if self.last_us is None:
            self.last_us = t_us
            return
        dt = (t_us - self.last_us) * 1e-6
        self.last_us = t_us
        if dt <= 0.0:
            return
        dt = min(dt, self.max_gap)

        # Attitude: integrate the bias-corrected gyro.
        w = [gyro[i] - self.gyro_bias[i] for i in range(3)]
        angle = math.sqrt(sum(c * c for c in w)) * dt
        if angle > 1e-12:
            s = math.sin(0.5 * angle) / (angle / dt)
            dq = [math.cos(0.5 * angle), w[0] * s, w[1] * s, w[2] * s]
            self.q = quat_normalize(quat_mul(self.q, dq))

        # Height: vertical acceleration, up, from the rotated specific force.
        a_down = quat_rotate(self.q, accel)[2] + self.g
        a_up = -a_down
        e = (self.baro_h - self.h) if self.baro_h is not None else 0.0
        self.h += (self.v + self.k1 * e) * dt
        self.v += (a_up - self.b + self.k2 * e) * dt
        self.b -= self.k3 * e * dt

    def update_baro(self, alt: float):
        if self.started:
            self.baro_h = alt - self.baro0

    def euler(self):
        return quat_to_euler(self.q)

    def tilt_cos(self) -> float:
        """Cosine of the angle between the body z axis and vertical."""
        w, x, y, z = self.q
        return 1.0 - 2.0 * (x * x + y * y)
