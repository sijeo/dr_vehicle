#!/usr/bin/env python3
"""Offline replay of dr_dead_reckoning_app_ins15_v3 on a recorded run.

Re-runs the navigation chain on the PC from the logs the app writes:
  imuframes_<stamp>.bin   50 Hz IMU frames (vehicle-frame accel, sensor gyro, SFLP gyro bias)
  navlog_<stamp>.csv      GNSS measurements (rows with gnss_fresh = 1)

and writes a navlog-compatible CSV that tools/plot_dr_log.py can plot (PNGs + KML).

The chain is a line-for-line Python port of
  platform/pi/test_app/imu_fusion.c   Mahony AHRS + gravity removal (a_fwd, w_up)
  platform/pi/dr_nav.c                planar EKF
  dr_dead_reckoning_app_ins15_v3.c    stationary detector, ZUPT/ZARU, GNSS gating, modes
Keep it in step with the C code when either changes.

--fixes selects the behaviour (comma separated, default: all but ahrsdr, rough, rawacc):
  gnss   one position per GNSS epoch (the GGA one) and epoch-aware jump check
         (driver/app fix: the RMC position repeats the previous epoch)
  ahrs   AHRS accel correction compensated for vehicle motion, low gain while moving
  ekf    GNSS velocity recovers a wrong speed sign; forward prior at low speed
  delay  GNSS measurements applied at their real time (state history), measured latencies
  reacq  after a DR period GNSS is used again only after GNSS_REACQ_N good fixes in a row
         (HDOP <= GNSS_REACQ_HDOP, none rejected)
  vlimit while dead-reckoning the speed is held within [DR_VMIN, last GNSS speed + margin]
  bias   gyro bias learnt at confirmed stops (the SFLP bias only at power-up)
  recent stationary detector: GNSS speed counts for 2 s after arrival (was 2 s after measurement time)
  ahrsdr no AHRS accelerometer correction while dead-reckoning (moving): the tilt error at the
         outage start stays constant and the EKF's ba (learnt against GNSS) cancels it
  agate  no AHRS tilt correction while accelerating / braking / turning (level accel departs from
         its 20 s mean by > AHRS_AGATE_MPS2)
  tiltcomp  add back the pitch the AHRS absorbed from accelerations: (kp/g) * integral(a_fwd)
  rough  no AHRS tilt correction on rough road (accelerometer std > AHRS_ROUGH_ACC_STD)
  turn   while dead-reckoning, speed measured in turns: v = level lateral accel / yaw rate
         (1 s means, |yaw rate| > TURN_W_MIN_DPS, no sign change); the speed from a_fwd drifts
         when the AHRS absorbs braking as tilt, a turn gives it back
  kpmove AHRS moving gain whenever navigating and not confirmed still (was: DR speed > 1 m/s;
         a DR speed stuck near 0 gave the fast gain, which took the next pull-away as tilt)
  norev  while dead-reckoning the speed stays >= 0 unless a stop was detected since the last
         forward speed measurement (a vehicle stops before it reverses)
  badr   at the start of dead-reckoning ba is set to its long-term mean (BA_LT_S, learnt with GNSS)
         instead of the current value, which follows the AHRS tilt transients
  nopos  speed-only pseudo-measurements (turn speed, DR speed bound) do not move the position
  still  stationary detector thresholds for an idling engine (acc std 0.20, gyro 0.5 / 0.4 dps)
  rawacc a_fwd = vehicle-frame forward accelerometer (gravity from mount/road pitch -> EKF ba)
         instead of the AHRS gravity-removed level accel
  none   the logged behaviour (use it to check that the port reproduces the log)

Usage:
  python tools/replay_dr.py platform/pi/nav_logs/navlog_2026-12-12_15-25-00.csv
  python tools/replay_dr.py navlog.csv --fixes none --out replay_orig.csv
  python tools/replay_dr.py navlog.csv --outage-test 90,30       # GNSS off 30 s in every 90 s
"""
from __future__ import annotations

import argparse
import math
import struct
import sys
from pathlib import Path

import numpy as np
import pandas as pd

D2R, R2D = math.pi / 180.0, 180.0 / math.pi

# ---- app constants (dr_dead_reckoning_app_ins15_v3.c) ----
GNSS_HDOP_MAX_GOOD, GNSS_HDOP_MAX_USABLE = 2.0, 5.0
MAX_GNSS_SPEED_MPS, MAX_GNSS_ACCEL_MPS2, MAX_GNSS_POS_JUMP_M, GNSS_MAX_DT_S = 45.0, 8.0, 60.0, 5.0
GNSS_MIN_EPOCH_S = 0.9
GNSS_COURSE_SPEED_MIN, GNSS_ALIGN_SPEED, GNSS_TIMEOUT_S = 3.0, 4.0, 2.0
STILL_GYRO_DPS, STILL_ACC_STD, STILL_ACC_STD_NO_GNSS, STILL_GNSS_SPEED, STILL_HOLD_S = 1.0, 0.20, 0.08, 0.30, 1.0
GNSS_LATENCY_S, GNSS_POS_SIGMA, GNSS_VEL_SIGMA = 0.10, 1.5, 0.15
# fix "delay": measured on the 2026-12-12 log (GNSS course/speed vs IMU yaw/accel cross-correlation)
GNSS_LAT_POS_S, GNSS_LAT_VEL_S = 1.75, 3.0
GNSS_HIST_S = 6.0
AHRS_ALONG = "none"         # longitudinal accel compensation for the AHRS: ekf | gnss | none (C: none)
AHRS_KP, AHRS_KI = 0.3, 0.0
AHRS_ACC_TOL = 0.10
# fix "ahrs" (imu_fusion.c)
AHRS_KP_MOVING = 0.05      # 2026-12-12 evening logs: 0.05 best of 0.02-0.1 (C default)
AHRS_MOVING_SPEED = 1.0
AHRS_REINIT_TILT_DEG = 20.0
# fix "reacq": after a DR period, GNSS is used again only after this many good fixes in a row
GNSS_REACQ_N, GNSS_REACQ_HDOP = 3, 3.0
# fix "vlimit": while dead-reckoning, speed is held within [DR_VMIN, last GNSS speed + margin]
DR_VMAX_MARGIN, DR_VMAX_RATE, DR_VMIN, DR_VLIMIT_SIGMA = 5.0, 0.0, -2.0, 0.3
# fix "bias": the SFLP gyro bias learns slow turns as bias while driving (2026-12-12 evening logs:
# vertical bias -0.14 -> -5.9 dps); learn the bias at confirmed stops instead
GYRO_BIAS_TAU_S = 5.0
# fix "rough": no AHRS tilt correction while the accelerometer 2 s std exceeds this (rough road)
AHRS_ROUGH_ACC_STD = 0.5
# fix "agate": no AHRS tilt correction while the level horizontal accel departs from its slow
# mean by more than this (braking / accelerating / turning): 2026-12-12 21-27-57, a 1.8 m/s^2
# braking tilted the AHRS ~3 deg and left +0.5 m/s^2 on a_fwd for ~20 s (+6.7 m/s in the outage)
AHRS_AGATE_MPS2, AHRS_AGATE_TAU_S = 0.4, 20.0
# fix "tiltcomp": model of the AHRS pitch absorption, added back to a_fwd (slow leak for robustness)
TILT_LEAK_S = 300.0
# fix "still": stationary detector from the 2026-12-12 evening logs (engine idling: acc std p90
# 0.10-0.15 at stops; gyro norm p97 0.35-0.45 at stops, p1 0.25-0.29 moving)
STILL2_ACC_STD, STILL2_GYRO_DPS, STILL2_GYRO_DPS_NO_GNSS = 0.20, 0.5, 0.4
# fix "turn": centripetal speed v = a_lat / w in turns. 2026-12-12 evening drives, 1 s means with
# |w| > 10 dps against GNSS speed: median error 0.7 m/s, ratio median 0.87-0.92
TURN_W_MIN_DPS, TURN_WIN_S, TURN_SIGMA, TURN_SIGMA_REL, TURN_SCALE = 4.0, 1.0, 0.2, 0.05, 1.0
TURN_ACC_SIGMA = 0.08       # m/s^2: lateral accel error (bank, roll), adds sigma_a / |w|
RW_BA = 0.002               # EKF ba random walk, m/s^2/sqrt(s) (C: dr_nav_default_cfg rw_ba)
BA_LT_S = 300.0             # fix "badr": time constant of the long-term ba mean used in DR
OUT_TAU_S = 2.0             # output smoothing time constant, s (0: output = filter state; C: OUT_TAU_S)
KPMOVE_DR_ONLY = True       # fix kpmove only while dead-reckoning
TURN_ALWAYS = False         # also with GNSS (default: dead-reckoning only)
MOUNT_CORR = None           # --mount-corr roll,pitch,yaw (deg): extra rotation of the vehicle frame


def mount_corr_matrix(roll, pitch, yaw):
    """Rotation applied to vehicle-frame vectors: v' = D v (small mount correction)."""
    cr, sr, cp, sp, cy, sy = (math.cos(roll * D2R), math.sin(roll * D2R), math.cos(pitch * D2R),
                              math.sin(pitch * D2R), math.cos(yaw * D2R), math.sin(yaw * D2R))
    Rx = np.array([[1, 0, 0], [0, cr, -sr], [0, sr, cr]])
    Ry = np.array([[cp, 0, sp], [0, 1, 0], [-sp, 0, cp]])
    Rz = np.array([[cy, -sy, 0], [sy, cy, 0], [0, 0, 1]])
    return Rz @ Ry @ Rx


# =============================================================== input
def load_frames(path: Path) -> pd.DataFrame:
    cache = path.with_suffix(".frames.pkl")
    if cache.exists() and cache.stat().st_mtime > path.stat().st_mtime:
        return pd.read_pickle(cache)
    sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "platform" / "pi" / "test_app"))
    from imu_rotation_dashboard import parse_frame  # noqa: E402
    keep = ["imu_time_ns", "flags", "acc_filt_x_mps2", "acc_filt_y_mps2", "acc_filt_z_mps2",
            "acc_unf_x_mps2", "acc_unf_y_mps2", "acc_unf_z_mps2",
            "acc_sensor_x_mps2", "acc_sensor_y_mps2", "acc_sensor_z_mps2",
            "gyro_sensor_raw_x_dps", "gyro_sensor_raw_y_dps", "gyro_sensor_raw_z_dps",
            "gyro_unf_x_dps", "gyro_unf_y_dps", "gyro_unf_z_dps",
            "gbias_sflp_x_dps", "gbias_sflp_y_dps", "gbias_sflp_z_dps",
            "acc_std_x", "acc_std_y", "acc_std_z", "gyro_norm_filt_dps",
            "q_ahrs_w", "q_ahrs_x", "q_ahrs_y", "q_ahrs_z", "lin_lvl_fwd_mps2", "fusion_flags"]
    data = path.read_bytes()
    rows, i = [], 0
    while i + 12 <= len(data):
        size = struct.unpack_from("!H", data, i + 6)[0]
        try:
            d = parse_frame(data[i:i + size])
            rows.append([d.get(k, np.nan) for k in keep])
        except ValueError:
            pass
        i += size if size > 0 else 1
    f = pd.DataFrame(rows, columns=keep)
    f["t"] = f["imu_time_ns"] * 1e-9
    f.to_pickle(cache)
    return f


def mount_from_frames(f: pd.DataFrame) -> np.ndarray:
    """Sensor->vehicle rotation (R_bv) from the vehicle-frame vs sensor-frame gyro (Procrustes)."""
    a = f[["gyro_sensor_raw_x_dps", "gyro_sensor_raw_y_dps", "gyro_sensor_raw_z_dps"]].to_numpy(float)
    b = f[["gyro_unf_x_dps", "gyro_unf_y_dps", "gyro_unf_z_dps"]].to_numpy(float)
    m = np.linalg.norm(a, axis=1) > 3.0
    a, b = a[m] - a[m].mean(0), b[m] - b[m].mean(0)
    u, _, vt = np.linalg.svd(b.T @ a)
    d = np.sign(np.linalg.det(u @ vt))
    return u @ np.diag([1, 1, d]) @ vt


def log_has_new_driver(nav: pd.DataFrame) -> bool:
    """Logs from the fixed GNSS driver (2026-12-12 evening on): within an epoch the RMC row brings
    the velocity and the GGA row the position, so a fresh row changes one or the other."""
    g = nav[nav["gnss_fresh"] == 1]
    pos_ch = (g.gnss_E.diff() != 0) | (g.gnss_N.diff() != 0)
    vel_ch = (g.gnss_speed_mps.diff() != 0) | (g.course_deg.diff() != 0)
    moving = g.gnss_speed_mps > 2
    return bool(((vel_ch & ~pos_ch) & moving).sum() > 0.3 * moving.sum())


def gnss_measurements(nav: pd.DataFrame, fix_gnss: bool, lat_pos: float, lat_vel: float) -> list[dict]:
    """GNSS measurements as the app's GNSS thread produced them (one per fresh navlog row).

    The navlog keeps only the last measurement per 0.1 s row; on this receiver each epoch gave
    RMC (new speed, position of the previous epoch) then GGA 0.1 s later (new position).
    fix_gnss=False reproduces that; True gives what the fixed driver delivers: velocity at
    RMC time, the GGA position once per epoch."""
    g = nav[nav["gnss_fresh"] == 1]
    rows = g[["time_s", "gnss_fix", "gnss_E", "gnss_N", "lat_deg", "lon_deg", "gnss_speed_mps",
              "course_deg", "hdop"]].to_numpy(float)
    out, prev = [], None
    new_driver = log_has_new_driver(nav)
    for k, (t, fix, e, n, lat, lon, spd, crs, hdop) in enumerate(rows):
        m = dict(t_arr=t, t=t - lat_pos, t_pos=t - lat_pos, t_vel=t - lat_vel, have_fix=int(fix) == 1, e=e, n=n, lat=lat, lon=lon,
                 speed=spd, course=crs, hdop=hdop, course_valid=spd >= GNSS_COURSE_SPEED_MIN)
        new_vel = prev is None or spd != prev["speed"] or crs != prev["course"] or t - prev["t_arr"] > 0.5
        second_of_epoch = prev is not None and t - prev["t_arr"] < 0.5
        if new_driver:              # logged with the fixed driver: rows are what it delivered
            pos_ch = prev is None or e != prev["e"] or n != prev["n"]
            vel_ch = prev is None or spd != prev["speed"] or crs != prev["course"]
            m["pos_fresh"], m["vel_fresh"] = pos_ch or not vel_ch, vel_ch or not pos_ch
        elif not fix_gnss:
            m["pos_fresh"], m["vel_fresh"] = True, new_vel
        else:
            # fixed driver: the second update of an epoch is the GGA position; the first (RMC)
            # carries velocity only, unless there is no second one (parked: GGA unchanged).
            nxt = rows[k + 1] if k + 1 < len(rows) else None
            has_second = nxt is not None and nxt[0] - t < 0.5
            if second_of_epoch:
                m["pos_fresh"], m["vel_fresh"] = True, False
            else:
                m["pos_fresh"], m["vel_fresh"] = not has_second, new_vel
        out.append(m)
        prev = m
    return out


# =============================================================== imu_fusion.c port
def quat_to_mat(q):
    w, x, y, z = q
    return np.array([[1 - 2 * (y * y + z * z), 2 * (x * y - w * z), 2 * (x * z + w * y)],
                     [2 * (x * y + w * z), 1 - 2 * (x * x + z * z), 2 * (y * z - w * x)],
                     [2 * (x * z - w * y), 2 * (y * z + w * x), 1 - 2 * (x * x + y * y)]])


def quat_from_euler(roll, pitch, yaw):
    cr, sr, cp, sp, cy, sy = (math.cos(roll / 2), math.sin(roll / 2), math.cos(pitch / 2),
                              math.sin(pitch / 2), math.cos(yaw / 2), math.sin(yaw / 2))
    q = np.array([cr * cp * cy + sr * sp * sy, sr * cp * cy - cr * sp * sy,
                  cr * sp * cy + sr * cp * sy, cr * cp * sy - sr * sp * cy])
    return q / np.linalg.norm(q)


class Mahony:
    def __init__(self, kp, ki):
        self.kp, self.ki = kp, ki
        self.q = np.array([1.0, 0, 0, 0])
        self.integral = np.zeros(3)
        self.initialized = False

    def init_from_accel(self, a):
        roll = math.atan2(a[1], a[2])
        pitch = math.atan2(-a[0], math.hypot(a[1], a[2]))
        self.q = quat_from_euler(roll, pitch, 0.0)
        self.integral[:] = 0
        self.initialized = True

    def update(self, gyro, acc, dt, use_acc, kp):
        gx, gy, gz = gyro
        qw, qx, qy, qz = self.q
        if use_acc:
            ax, ay, az = acc / np.linalg.norm(acc)
            vx = 2 * (qx * qz - qw * qy)
            vy = 2 * (qw * qx + qy * qz)
            vz = qw * qw - qx * qx - qy * qy + qz * qz
            ex, ey, ez = ay * vz - az * vy, az * vx - ax * vz, ax * vy - ay * vx
            if self.ki > 0:
                self.integral += self.ki * np.array([ex, ey, ez]) * dt
            gx += kp * ex; gy += kp * ey; gz += kp * ez
        gx += self.integral[0]; gy += self.integral[1]; gz += self.integral[2]
        h = 0.5 * dt
        q = np.array([qw + (-qx * gx - qy * gy - qz * gz) * h,
                      qx + (qw * gx + qy * gz - qz * gy) * h,
                      qy + (qw * gy - qx * gz + qz * gx) * h,
                      qz + (qw * gz + qx * gy - qy * gx) * h])
        self.q = q / np.linalg.norm(q)


def angle_deg(a, b):
    c = np.dot(a, b) / (np.linalg.norm(a) * np.linalg.norm(b))
    return math.degrees(math.acos(max(-1.0, min(1.0, c))))


# =============================================================== dr_nav.c port
PE, PN, V, PSI, BG, BA, SG, NX = range(8)
APPLIED, REJECTED, REANCHORED, SKIPPED, REALIGNED = 0, 1, 2, 3, 4


def wrap_pi(a):
    return (a + math.pi) % (2 * math.pi) - math.pi


class DrNav:
    def __init__(self, fix_ekf: bool):
        self.fix = fix_ekf
        self.sigma_acc, self.sigma_gyro, self.sigma_slip = 0.15, 0.05 * D2R, 0.05
        self.rw_bg, self.rw_ba, self.rw_sg = 0.0005 * D2R, RW_BA, 1e-5
        self.zupt_sigma, self.zaru_sigma, self.nis_gate, self.reanchor_after = 0.02, 0.01 * D2R, 13.8, 5
        self.x = np.zeros(NX)
        self.P = np.zeros((NX, NX))
        self.P[PE, PE] = self.P[PN, PN] = 100.0
        self.P[V, V] = 4.0
        self.P[PSI, PSI] = math.pi ** 2
        self.P[BG, BG] = (0.02 * D2R) ** 2
        self.P[BA, BA] = 0.10 ** 2
        self.P[SG, SG] = 0.01 ** 2
        self.positioned = self.aligned = False
        self.pos_reject_run = self.vel_reject_run = 0
        self.n_reanchor = self.n_realign = 0

    def _zero_cross(self, i):
        d = self.P[i, i]
        self.P[i, :] = 0; self.P[:, i] = 0; self.P[i, i] = d

    def set_position(self, e, n, sigma):
        self.x[PE], self.x[PN] = e, n
        self._zero_cross(PE); self._zero_cross(PN)
        self.P[PE, PE] = self.P[PN, PN] = sigma * sigma
        self.positioned = True
        self.pos_reject_run = 0

    def align(self, psi, v, sp, sv):
        self.x[PSI], self.x[V] = wrap_pi(psi), v
        self._zero_cross(PSI); self._zero_cross(V)
        self.P[PSI, PSI], self.P[V, V] = sp * sp, sv * sv
        self.aligned = True

    def predict(self, a_fwd, w_up, dt):
        if dt <= 0 or dt > 0.2:
            return
        psi, v = self.x[PSI], self.x[V]
        c, s = math.cos(psi), math.sin(psi)
        w = (1 + self.x[SG]) * w_up - self.x[BG]
        self.x[V] += (a_fwd - self.x[BA]) * dt
        self.x[PSI] = wrap_pi(psi + w * dt)
        F = np.eye(NX)
        if self.aligned:
            self.x[PE] += v * c * dt
            self.x[PN] += v * s * dt
            F[PE, V], F[PE, PSI] = c * dt, -v * s * dt
            F[PN, V], F[PN, PSI] = s * dt, v * c * dt
        F[V, BA] = -dt
        F[PSI, BG] = -dt
        F[PSI, SG] = w_up * dt
        self.P = F @ self.P @ F.T
        self.P[PE, PE] += self.sigma_slip ** 2 * dt
        self.P[PN, PN] += self.sigma_slip ** 2 * dt
        self.P[V, V] += self.sigma_acc ** 2 * dt
        self.P[PSI, PSI] += self.sigma_gyro ** 2 * dt
        self.P[BG, BG] += self.rw_bg ** 2 * dt
        self.P[BA, BA] += self.rw_ba ** 2 * dt
        self.P[SG, SG] += self.rw_sg ** 2 * dt
        if not self.aligned and self.P[PSI, PSI] > math.pi ** 2:
            self.P[PSI, PSI] = math.pi ** 2

    def _kf(self, H, y, R, apply, frozen=()):
        PHt = self.P @ H.T
        S = H @ PHt + np.diag(R)
        try:
            Si = np.linalg.inv(S)
        except np.linalg.LinAlgError:
            return math.inf
        nis = float(y @ Si @ y)
        if not apply:
            return nis
        K = PHt @ Si
        for i in frozen:                        # suboptimal gain: these states keep their value
            K[i, :] = 0.0                       # (Joseph form below stays consistent)
        self.x += K @ y
        self.x[PSI] = wrap_pi(self.x[PSI])
        A = np.eye(NX) - K @ H
        P = A @ self.P @ A.T + K @ np.diag(R) @ K.T
        self.P = 0.5 * (P + P.T)
        return nis

    def update_pos(self, e, n, sigma):
        if not self.positioned:
            self.set_position(e, n, sigma); return REANCHORED, 0.0
        if not self.aligned:
            self.set_position(e, n, sigma); return SKIPPED, 0.0
        H = np.zeros((2, NX)); H[0, PE] = H[1, PN] = 1
        y = np.array([e - self.x[PE], n - self.x[PN]])
        R = np.array([sigma * sigma] * 2)
        nis = self._kf(H, y, R, False)
        if nis > self.nis_gate:
            self.pos_reject_run += 1
            if self.pos_reject_run >= self.reanchor_after:
                self.set_position(e, n, sigma)
                self.n_reanchor += 1
                if self.fix:          # the speed / heading that caused the drift are suspect too
                    self.P[V, V] = max(self.P[V, V], 4.0)
                    self.P[PSI, PSI] = max(self.P[PSI, PSI], (10 * D2R) ** 2)
                return REANCHORED, nis
            return REJECTED, nis
        self.pos_reject_run = 0
        self._kf(H, y, R, True)
        return APPLIED, nis

    def update_vel(self, ve, vn, sigma):
        if not self.aligned:
            return SKIPPED, 0.0
        psi, v = self.x[PSI], self.x[V]
        c, s = math.cos(psi), math.sin(psi)
        H = np.zeros((2, NX))
        H[0, V], H[0, PSI] = c, -v * s
        H[1, V], H[1, PSI] = s, v * c
        y = np.array([ve - v * c, vn - v * s])
        R = np.array([sigma * sigma] * 2)
        nis = self._kf(H, y, R, False)
        if nis > 4 * self.nis_gate:
            if self.fix:
                self.vel_reject_run += 1
                if self.vel_reject_run >= 2:
                    self.align(math.atan2(vn, ve), math.hypot(ve, vn), 5 * D2R, 0.3)
                    self.vel_reject_run = 0
                    self.n_realign += 1
                    return REALIGNED, nis
            return REJECTED, nis
        self.vel_reject_run = 0
        self._kf(H, y, R, True)
        return APPLIED, nis

    def update_speed(self, speed, sigma, frozen=()):
        H = np.zeros((1, NX))
        if self.fix and speed > 1.0:            # a road vehicle drives forward
            H[0, V] = 1.0
            y = np.array([speed - self.x[V]])
        else:
            sgn = -1.0 if self.x[V] < 0 else 1.0
            H[0, V] = sgn
            y = np.array([speed - abs(self.x[V])])
        self._kf(H, y, np.array([sigma * sigma]), True, frozen)
        return APPLIED

    def update_zupt(self):
        H = np.zeros((1, NX)); H[0, V] = 1
        self._kf(H, np.array([-self.x[V]]), np.array([self.zupt_sigma ** 2]), True)

    def update_zaru(self, w):
        H = np.zeros((1, NX)); H[0, BG] = 1
        self._kf(H, np.array([w - self.x[BG]]), np.array([self.zaru_sigma ** 2]), True)


# =============================================================== app loop
def gnss_validate(prev, cur, fix_gnss):
    if not cur["have_fix"]:
        return 1
    if not (math.isfinite(cur["e"]) and math.isfinite(cur["n"])):
        return 8                                   # before the ENU origin was set
    if cur["speed"] < 0 or cur["speed"] > MAX_GNSS_SPEED_MPS:
        return 4
    if cur["hdop"] > GNSS_HDOP_MAX_USABLE:
        return 5
    if prev is not None and cur["pos_fresh"]:
        dt = cur["t"] - prev["t"]
        if 0 < dt <= GNSS_MAX_DT_S:
            jump = math.hypot(cur["e"] - prev["e"], cur["n"] - prev["n"])
            if fix_gnss:
                if jump == 0.0 and cur["speed"] > 1.5:      # repeated position: not a new measurement
                    cur["pos_fresh"] = False
                dt = max(dt, GNSS_MIN_EPOCH_S)
            if cur["pos_fresh"] and (jump > MAX_GNSS_POS_JUMP_M or jump / dt > MAX_GNSS_SPEED_MPS):
                return 6
            if abs(cur["speed"] - prev["speed"]) / dt > MAX_GNSS_ACCEL_MPS2:
                return 7
    h = cur["hdop"]
    cur["r_scale"] = 1.0 if h <= GNSS_HDOP_MAX_GOOD else (h * h / 4.0 if h <= 4.0 else 6.25)
    return 0


def run(frames, nav, fixes, outage, t_start):
    fix_gnss, fix_ahrs, fix_ekf, fix_delay = ("gnss" in fixes, "ahrs" in fixes, "ekf" in fixes,
                                              "delay" in fixes)
    fix_rawacc = "rawacc" in fixes
    fix_reacq, fix_vlimit = "reacq" in fixes, "vlimit" in fixes
    fix_bias, fix_recent = "bias" in fixes, "recent" in fixes
    fix_ahrsdr = "ahrsdr" in fixes
    fix_rough, fix_still = "rough" in fixes, "still" in fixes
    fix_agate = "agate" in fixes
    fix_tilt = "tiltcomp" in fixes
    fix_turn = "turn" in fixes
    fix_kpmove, fix_norev = "kpmove" in fixes, "norev" in fixes
    fix_badr = "badr" in fixes
    fix_nopos = "nopos" in fixes
    out_off = None
    ba_lt, was_dr = None, False
    tw = dict(ay=0.0, w=0.0, T=0.0, wmin=1e9, wmax=-1e9)   # turn-speed window (fix turn)
    n_turn = 0
    tilt_hat = 0.0                                  # modelled AHRS pitch absorption, rad (fix tiltcomp)
    kp_applied = 0.0
    a_lp = np.zeros(2)                              # slow mean of the level horizontal accel (fix agate)
    a_trans = np.zeros(2)
    R_bv = mount_from_frames(frames[frames.t > t_start])
    lat_pos, lat_vel = (GNSS_LAT_POS_S, GNSS_LAT_VEL_S) if fix_delay else (GNSS_LATENCY_S, GNSS_LATENCY_S)
    meas = gnss_measurements(nav, fix_gnss, lat_pos, lat_vel)
    hist_t, hist_x = [], []                      # EKF state history for delayed GNSS measurements

    def hist_at(tm):
        """EKF state (pE, pN, v, psi) at time tm (nearest stored sample)."""
        if not hist_t:
            return nav_f.x[[PE, PN, V, PSI]].copy()
        i = min(max(np.searchsorted(hist_t, tm), 0), len(hist_t) - 1)
        return hist_x[i]

    def shift_hist(x_before):
        """Apply the correction just made to the stored states too, so that 'now minus then'
        is propagation only (otherwise a correction would be counted again)."""
        if not fix_delay or not hist_x:
            return
        dx = nav_f.x[[PE, PN, V, PSI]] - x_before[[PE, PN, V, PSI]]
        dx[3] = wrap_pi(dx[3])
        if np.any(dx != 0):
            for hx in hist_x:
                hx += dx
    # validation runs in the GNSS thread, in arrival order
    prev = None
    for m in meas:
        m["reject"] = gnss_validate(prev, m, fix_gnss)
        if m["reject"] == 0 and m["pos_fresh"]:
            prev = m
    f = frames[frames.t >= t_start].reset_index(drop=True)
    t_arr = f.t.to_numpy()
    acc_v = f[["acc_filt_x_mps2", "acc_filt_y_mps2", "acc_filt_z_mps2"]].to_numpy(float)
    g_raw = f[["gyro_sensor_raw_x_dps", "gyro_sensor_raw_y_dps", "gyro_sensor_raw_z_dps"]].to_numpy(float) * D2R
    gb = f[["gbias_sflp_x_dps", "gbias_sflp_y_dps", "gbias_sflp_z_dps"]].to_numpy(float) * D2R
    acc_std = f[["acc_std_x", "acc_std_y", "acc_std_z"]].max(axis=1).to_numpy(float)
    gyro_norm = f["gyro_norm_filt_dps"].to_numpy(float)
    bump = (f["flags"].to_numpy(int) >> 4) & 1
    rest = gyro_norm < 0.5
    g_ref = float(np.median(np.linalg.norm(acc_v[rest], axis=1))) if rest.sum() > 100 else 9.80665
    if MOUNT_CORR is not None:                      # extra mount rotation (vehicle frame), deg roll,pitch,yaw
        D = mount_corr_matrix(*MOUNT_CORR)
        acc_v = acc_v @ D.T
        R_bv = D @ R_bv
    gbias_own = None                                # fix "bias": gyro bias learnt at confirmed stops only
    was_still = False

    ahrs = Mahony(AHRS_KP, AHRS_KI)
    nav_f = DrNav(fix_ekf)
    t0 = nav.time_s.iloc[0]
    G = dict(last=None, t_last_used=-1.0, good_run=0, v_ref=None, t_vlim=-1.0, n_held=0, may_rev=True)
    still_since, still_w = -1.0, []
    t_prev, t_log, t_zupt = None, -1.0, -1.0
    gi = 0
    rows = []
    v_gnss_prev = None
    a_long = 0.0
    used = dict(pos=0, vel=0, snap=0, reject=0, fresh=0, reacq=0)
    a_, e2 = 6378137.0, 6.69437999014e-3
    gg = nav[(nav.gnss_fresh == 1) & np.isfinite(nav.gnss_E) & np.isfinite(nav.lat_deg)]
    lat_r = float(gg.lat_deg.iloc[0])
    s_ = math.sin(lat_r * D2R); w_ = math.sqrt(1 - e2 * s_ * s_)
    mlat, mlon = a_ * (1 - e2) / w_ ** 3, a_ / w_ * math.cos(lat_r * D2R)
    lat0 = float(np.median(gg.lat_deg - gg.gnss_N / mlat * R2D))       # ENU origin of the log
    lon0 = float(np.median(gg.lon_deg - gg.gnss_E / mlon * R2D))

    for k in range(len(f)):
        t = t_arr[k]
        dt = 0.0 if t_prev is None else t - t_prev
        t_prev = t
        if fix_bias:
            w_raw = R_bv @ g_raw[k]
            if gbias_own is None and np.any(gb[k] != 0):
                gbias_own = gb[k].copy()            # SFLP bias while parked at power-up (once delivered)
            elif gbias_own is not None and was_still and dt > 0:
                gbias_own += min(dt / GYRO_BIAS_TAU_S, 1.0) * (w_raw - gbias_own)
            wv = w_raw - (gbias_own if gbias_own is not None else gb[k])
        else:
            wv = R_bv @ g_raw[k] - gb[k]
        a = acc_v[k]
        # ---- AHRS ----
        gnss_recent = (G["last"] is not None and t - (G["last"]["t_arr"] if fix_recent else G["last"]["t"]) < 2.0
                       and G["last"]["reject"] == 0)
        acc_ahrs, kp = a, AHRS_KP
        if fix_ahrs:
            spd = G["last"]["speed"] if (gnss_recent and not fix_delay) else abs(nav_f.x[V])
            if fix_delay and not nav_f.aligned:
                spd = 0.0                             # C: no filter speed before alignment
            if AHRS_ALONG == "gnss":
                al = a_long if gnss_recent else 0.0
            elif AHRS_ALONG == "ekf" and len(hist_t) > 60:
                al = (nav_f.x[V] - hist_x[-50][2]) / max(t - hist_t[-50], 0.2)
            else:
                al = 0.0
            acc_ahrs = a - np.array([al, spd * wv[2], 0.0])
            kpm = fix_kpmove and nav_f.aligned and not was_still
            if KPMOVE_DR_ONLY:
                kpm = kpm and G["t_last_used"] > 0 and t - G["t_last_used"] >= GNSS_TIMEOUT_S
            if spd > AHRS_MOVING_SPEED or kpm:
                kp = AHRS_KP_MOVING
        if (fix_ahrsdr and nav_f.aligned and G["t_last_used"] > 0 and t - G["t_last_used"] >= GNSS_TIMEOUT_S
                and abs(nav_f.x[V]) > AHRS_MOVING_SPEED):
            acc_ok_dr = False                         # DR: tilt from the gyro only, error held at the outage start
        else:
            acc_ok_dr = True
        acc_ok = abs(np.linalg.norm(acc_ahrs) - g_ref) < AHRS_ACC_TOL * g_ref and not bump[k]
        if fix_agate and not was_still and (abs(a_trans[0]) > AHRS_AGATE_MPS2 or abs(a_trans[1]) > AHRS_AGATE_MPS2):
            acc_ok = False                            # accelerating / braking: not a tilt reference
        if fix_rough and acc_std[k] > AHRS_ROUGH_ACC_STD:
            acc_ok = False                            # rough road: the accelerometer is no tilt reference
        if not ahrs.initialized:
            if acc_ok:
                ahrs.init_from_accel(a)
        elif 0 < dt <= 0.05:
            ahrs.update(wv, acc_ahrs, dt, acc_ok and acc_ok_dr, kp)
            kp_applied = kp if (acc_ok and acc_ok_dr) else 0.0
            if fix_ahrs and gyro_norm[k] < 2.0 and abs(np.linalg.norm(a) - g_ref) < 0.03 * g_ref:
                R = quat_to_mat(ahrs.q)
                if angle_deg(a, R[2]) > AHRS_REINIT_TILT_DEG:     # attitude lost: restart from gravity
                    ahrs.init_from_accel(a)
        R = quat_to_mat(ahrs.q)
        yaw = math.atan2(R[1, 0], R[0, 0])
        cy, sy = math.cos(yaw), math.sin(yaw)
        Rz_inv = np.array([[cy, sy, 0], [-sy, cy, 0], [0, 0, 1]])
        a_lvl = Rz_inv @ R @ a
        a_fwd = a[0] if fix_rawacc else a_lvl[0]      # rawacc: gravity leak left to the EKF's ba
        if fix_tilt and dt > 0:
            # The AHRS turns its pitch toward the accelerometer at rate kp * (level accel / g): the
            # tilt it absorbs from an acceleration is (kp/g) * integral(a_fwd). Add it back; the
            # constant left over (true tilt error at the start) is the EKF's ba.
            tilt_hat += kp_applied * a_lvl[0] / g_ref * dt
            tilt_hat -= tilt_hat * min(dt / TILT_LEAK_S, 1.0)
            a_fwd = a_lvl[0] + g_ref * tilt_hat
        if fix_agate and dt > 0:
            hz = np.array([a_lvl[0], a_lvl[1] - abs(nav_f.x[V]) * w_up])   # minus centripetal
            a_lp += min(dt / AHRS_AGATE_TAU_S, 1.0) * (hz - a_lp)
            a_trans = hz - a_lp
        w_up = R[2] @ wv
        # ---- stationary detector ----
        if fix_still:
            imu_still = (gyro_norm[k] < (STILL2_GYRO_DPS if gnss_recent else STILL2_GYRO_DPS_NO_GNSS)
                         and acc_std[k] < STILL2_ACC_STD)
        else:
            imu_still = gyro_norm[k] < STILL_GYRO_DPS and acc_std[k] < (STILL_ACC_STD if gnss_recent else STILL_ACC_STD_NO_GNSS)
        gnss_slow = not gnss_recent or G["last"]["speed"] < STILL_GNSS_SPEED
        if imu_still and gnss_slow:
            if still_since < 0:
                still_since = t
        else:
            still_since = -1.0
        still = still_since >= 0 and t - still_since >= STILL_HOLD_S
        was_still = still
        if still:
            G["may_rev"] = True
        # ---- navigation ----
        nav_f.predict(a_fwd, w_up, dt)
        p_pred = nav_f.x[[PE, PN]].copy()
        hist_t.append(t); hist_x.append(nav_f.x[[PE, PN, V, PSI]].copy())
        if hist_t[0] < t - GNSS_HIST_S - 1.0:
            cut = int(np.searchsorted(hist_t, t - GNSS_HIST_S))
            del hist_t[:cut]; del hist_x[:cut]
        zupt_now = False
        if still:
            still_w.append(w_up)
            if t - t_zupt >= 0.1:
                xb = nav_f.x.copy()
                nav_f.update_zupt(); nav_f.update_zaru(float(np.mean(still_w)))
                shift_hist(xb)
                still_w, t_zupt, zupt_now = [], t, True
        else:
            still_w = []
        # ---- GNSS ----
        while gi < len(meas) and meas[gi]["t_arr"] <= t:
            m = meas[gi]; gi += 1
            G["last"] = m; used["fresh"] = 1
            if m["reject"]:
                used["reject"] = 1
                if m["pos_fresh"] and not (outage and in_outage(t, t_start, outage)):
                    G["good_run"] = 0
                continue
            if outage and in_outage(t, t_start, outage):
                continue
            if m["pos_fresh"]:            # good-fix run (any rejected fix above ended it)
                G["good_run"] = G["good_run"] + 1 if not (m["hdop"] > GNSS_REACQ_HDOP) else 0   # unknown HDOP counts as good
            in_dr = nav_f.aligned and G["t_last_used"] > 0 and t - G["t_last_used"] >= GNSS_TIMEOUT_S
            if fix_reacq and in_dr and G["good_run"] < GNSS_REACQ_N:
                G["n_held"] += 1; used["reacq"] = 1
                continue
            if m["vel_fresh"]:
                if v_gnss_prev is not None and 0.5 < m["t"] - v_gnss_prev[0] < 2.5:
                    a_long = (m["speed"] - v_gnss_prev[1]) / (m["t"] - v_gnss_prev[0])
                v_gnss_prev = (m["t"], m["speed"])
            lag = min(max(t - m["t"], 0.0), 1.0)
            v, psi = nav_f.x[V], nav_f.x[PSI]
            sig = GNSS_POS_SIGMA * math.sqrt(m.get("r_scale", 1.0))
            if m["pos_fresh"]:
                e, n = m["e"], m["n"]
                if fix_delay and nav_f.aligned:
                    # innovation against the state at measurement time, applied to the current state
                    h = hist_at(m["t_pos"])
                    e += nav_f.x[PE] - h[0]; n += nav_f.x[PN] - h[1]
                elif nav_f.aligned:
                    e += v * math.cos(psi) * lag; n += v * math.sin(psi) * lag
                xb = nav_f.x.copy()
                r, nis = nav_f.update_pos(e, n, sig)
                shift_hist(xb)
                used["nis_pos"] = nis
                if r == APPLIED:
                    used["pos"] = 1; G["t_last_used"] = t
                if r == REANCHORED and nav_f.aligned:
                    used["snap"] = 1; G["t_last_used"] = t
            if m["vel_fresh"]:
                psi_g = math.pi / 2 - m["course"] * D2R
                spd_g = m["speed"]
                if fix_delay:
                    h = hist_at(m["t_vel"])
                    psi_g += nav_f.x[PSI] - h[3]           # rotate by the yaw change since then
                    spd_g = max(spd_g + abs(nav_f.x[V]) - abs(h[2]), 0.0)
                ve, vn = spd_g * math.cos(psi_g), spd_g * math.sin(psi_g)
                xb = nav_f.x.copy()
                if not nav_f.aligned and nav_f.positioned and m["course_valid"] and m["speed"] > GNSS_ALIGN_SPEED:
                    nav_f.align(psi_g, spd_g, 3 * D2R, 0.3)
                elif nav_f.aligned:
                    if m["course_valid"] and m["speed"] > GNSS_COURSE_SPEED_MIN:
                        r, _ = nav_f.update_vel(ve, vn, GNSS_VEL_SIGMA)
                    else:
                        r = nav_f.update_speed(spd_g, GNSS_VEL_SIGMA)
                    if r in (APPLIED, REALIGNED):
                        used["vel"] = 1; G["t_last_used"] = t
                        G["v_ref"] = spd_g
                        if spd_g > 1.0:
                            G["may_rev"] = False
                shift_hist(xb)
        # ---- long-term ba (fix badr) ----
        if fix_badr and nav_f.aligned and dt > 0:
            now_dr = G["t_last_used"] > 0 and t - G["t_last_used"] >= GNSS_TIMEOUT_S
            if not now_dr:
                ba_lt = nav_f.x[BA] if ba_lt is None else ba_lt + min(dt / BA_LT_S, 1.0) * (nav_f.x[BA] - ba_lt)
            elif not was_dr and ba_lt is not None:
                nav_f.x[BA] = ba_lt
            was_dr = now_dr
        # ---- speed from the turn rate (centripetal: a_lat = v * w) ----
        if fix_turn and 0 < dt <= 0.05:
            tw["ay"] += a_lvl[1] * dt; tw["w"] += w_up * dt; tw["T"] += dt
            tw["wmin"] = min(tw["wmin"], w_up); tw["wmax"] = max(tw["wmax"], w_up)
            if tw["T"] >= TURN_WIN_S:
                ay, w = tw["ay"] / tw["T"], tw["w"] / tw["T"]
                in_dr = G["t_last_used"] > 0 and t - G["t_last_used"] >= GNSS_TIMEOUT_S
                if (nav_f.aligned and (in_dr or TURN_ALWAYS) and tw["wmin"] * tw["wmax"] > 0
                        and abs(w) > TURN_W_MIN_DPS * D2R and not was_still):
                    vt = TURN_SCALE * ay / w
                    if 1.0 < vt < MAX_GNSS_SPEED_MPS:
                        xb = nav_f.x.copy()
                        nav_f.update_speed(vt, math.hypot(TURN_SIGMA + TURN_SIGMA_REL * vt, TURN_ACC_SIGMA / abs(w)),
                                           (PE, PN) if fix_nopos else ())
                        shift_hist(xb)
                        used["turn"] = vt; n_turn += 1
                        G["may_rev"] = False
                tw = dict(ay=0.0, w=0.0, T=0.0, wmin=1e9, wmax=-1e9)
        # ---- speed limit while dead-reckoning ----
        if (fix_vlimit and nav_f.aligned and G["v_ref"] is not None and G["t_last_used"] > 0
                and t - G["t_last_used"] >= GNSS_TIMEOUT_S and t - G["t_vlim"] >= 0.1):
            G["t_vlim"] = t
            t_out = t - G["t_last_used"]
            vmax = G["v_ref"] + DR_VMAX_MARGIN + DR_VMAX_RATE * t_out
            v = nav_f.x[V]
            vmin = DR_VMIN if (G["may_rev"] or not fix_norev) else 0.0
            lim = vmax if v > vmax else (vmin if v < vmin else None)
            if lim is not None:
                xb = nav_f.x.copy()
                H = np.zeros((1, NX)); H[0, V] = 1.0
                nav_f._kf(H, np.array([lim - v]), np.array([DR_VLIMIT_SIGMA ** 2]), True, (PE, PN) if fix_nopos else ())
                shift_hist(xb)
        # ---- smoothed output: corrections blended in over OUT_TAU_S, re-anchors jump ----
        if OUT_TAU_S > 0 and nav_f.positioned:
            if used["snap"] or out_off is None:
                out_off = np.zeros(2)
            else:
                out_off += nav_f.x[[PE, PN]] - p_pred
                out_off *= math.exp(-dt / OUT_TAU_S) if dt > 0 else 1.0
        p_out = nav_f.x[[PE, PN]] - (out_off if out_off is not None else 0.0)
        if not nav_f.positioned:
            mode = "WAIT_GNSS"
        elif not nav_f.aligned:
            mode = "ALIGNING"
        else:
            mode = "NAV_GNSS" if G["t_last_used"] > 0 and t - G["t_last_used"] < GNSS_TIMEOUT_S else "NAV_DR"
        # ---- log at 10 Hz ----
        if t - t_log >= 0.1:
            t_log = t
            gm = G["last"]
            lat = lat0 + p_out[1] / mlat * R2D if nav_f.positioned else np.nan
            lon = lon0 + p_out[0] / mlon * R2D if nav_f.positioned else np.nan
            ok = gm is not None and gm["reject"] == 0 and nav_f.positioned
            eE = nav_f.x[PE] - gm["e"] if ok else np.nan
            eN = nav_f.x[PN] - gm["n"] if ok else np.nan
            sim = bool(outage) and in_outage(t, t_start, outage)
            rows.append(dict(
                time_s=t, mode=mode, ekf_lat=lat, ekf_lon=lon, E=nav_f.x[PE], N=nav_f.x[PN], E_out=p_out[0], N_out=p_out[1], speed_mps=nav_f.x[V],
                heading_enu_deg=nav_f.x[PSI] * R2D, heading_cog_deg=(450 - nav_f.x[PSI] * R2D) % 360,
                bg_dps=nav_f.x[BG] * R2D, ba_mps2=nav_f.x[BA], sg=nav_f.x[SG],
                gnss_fix=int(gm["have_fix"]) if gm else 0, gnss_fresh=used["fresh"],
                lat_deg=gm["lat"] if gm else np.nan, lon_deg=gm["lon"] if gm else np.nan,
                gnss_speed_mps=gm["speed"] if gm else np.nan, course_deg=gm["course"] if gm else np.nan,
                hdop=gm["hdop"] if gm else np.nan, gnss_E=gm["e"] if gm else np.nan, gnss_N=gm["n"] if gm else np.nan,
                err_E=eE, err_N=eN, err_H=math.hypot(eE, eN) if ok else np.nan,
                gnss_reject=used["reject"], gnss_used_pos=used["pos"], gnss_used_vel=used["vel"],
                snap_applied=used["snap"], reacq_active=used["reacq"], turn_speed=used.get("turn", np.nan), nis_pos=used.get("nis_pos", np.nan),
                outage_s=(t - G["t_last_used"]) if nav_f.aligned and G["t_last_used"] > 0 else 0.0,
                outage_sim=int(sim), zupt_active=int(zupt_now or still), a_fwd_mps2=a_fwd, w_up_dps=w_up * R2D,
                pitch_deg=-math.asin(max(-1.0, min(1.0, R[2, 0]))) * R2D, roll_deg=math.atan2(R[2, 1], R[2, 2]) * R2D))
            used = dict(pos=0, vel=0, snap=0, reject=0, fresh=0, reacq=0, nis_pos=used.get("nis_pos", np.nan))
    out = pd.DataFrame(rows)
    out.attrs.update(reanchors=nav_f.n_reanchor, realigns=nav_f.n_realign, held=G["n_held"], turn_updates=n_turn)
    return out


def in_outage(t, t_start, outage):
    """outage: (period, length) from the replay start, or ("log", times, flags) = the log's own."""
    if not outage:
        return False
    if outage[0] == "log":
        i = min(np.searchsorted(outage[1], t), len(outage[1]) - 1)
        return bool(outage[2][i])
    return fmod_ok(t - t_start, outage)


def fmod_ok(t, outage):
    period, length = outage
    return math.fmod(t, period) > period - length


# =============================================================== metrics
def metrics(rep: pd.DataFrame, nav: pd.DataFrame, t_start: float, ref_lat: float) -> dict:
    """Errors against a GNSS reference that does not depend on the replay's own gating:
    the fresh GNSS positions of the log (second update of each epoch = current position)."""
    g = nav[(nav.gnss_fresh == 1) & (nav.hdop <= 5.0)]
    ref_t = g.time_s.to_numpy(); ref_e = g.gnss_E.to_numpy(); ref_n = g.gnss_N.to_numpy()
    # keep the newest position per epoch
    keep = np.r_[np.diff(ref_t) > 0.5, True]
    ref_t, ref_e, ref_n = ref_t[keep] - ref_lat, ref_e[keep], ref_n[keep]
    track = np.c_[ref_e, ref_n]
    r = rep[rep["mode"].isin(["NAV_GNSS", "NAV_DR"])]
    e = np.interp(ref_t, r.time_s, r.E, left=np.nan, right=np.nan)
    n = np.interp(ref_t, r.time_s, r.N, left=np.nan, right=np.nan)
    err = np.hypot(e - ref_e, n - ref_n)
    ok = np.isfinite(err)
    t_end_gnss = ref_t[-1]
    tail = r[r.time_s > t_end_gnss + 5]
    out = dict(err_vs_gnss_median=float(np.nanmedian(err[ok])), err_vs_gnss_p95=float(np.nanpercentile(err[ok], 95)))
    if len(tail):
        p = tail[["E", "N"]].to_numpy()[::10]
        d = np.min(np.hypot(p[:, None, 0] - track[None, :, 0], p[:, None, 1] - track[None, :, 1]), axis=1)
        out.update(tail_s=float(tail.time_s.iloc[-1] - tail.time_s.iloc[0]),
                   tail_dist_to_road_median=float(np.median(d)), tail_dist_to_road_max=float(d.max()),
                   tail_end_dist_to_road=float(d[-1]))
    # simulated outages: error at the end against the GNSS reference
    sim = rep["outage_sim"].to_numpy(int).astype(bool) & rep["mode"].isin(["NAV_GNSS", "NAV_DR"]).to_numpy()
    if sim.any():
        mm = np.r_[False, sim, False]
        d = np.diff(mm.astype(int))
        ends, errs, pcts = [], [], []
        for a, b in zip(np.where(d == 1)[0], np.where(d == -1)[0] - 1):
            te = rep.time_s.iloc[b]
            j = np.argmin(np.abs(ref_t - te))
            if abs(ref_t[j] - te) > 0.6 or te > t_end_gnss:
                continue
            seg = rep.iloc[a:b + 1]
            dist = float(np.sum(np.abs(seg.speed_mps.to_numpy()) * np.r_[0, np.diff(seg.time_s)]))
            gdist = float(np.sum(np.interp(seg.time_s, ref_t, np.r_[0, np.hypot(np.diff(ref_e), np.diff(ref_n))]
                                           / np.maximum(np.r_[1, np.diff(ref_t)], 0.5))) * 0.1)
            if gdist < 20:
                continue
            ee = math.hypot(np.interp(ref_t[j], rep.time_s, rep.E) - ref_e[j],
                            np.interp(ref_t[j], rep.time_s, rep.N) - ref_n[j])
            errs.append(ee); pcts.append(100 * ee / gdist); ends.append(te)
        if errs:
            out.update(outages_n=len(errs), outage_end_err_median=float(np.median(errs)),
                       outage_end_err_p90=float(np.percentile(errs, 90)),
                       outage_err_pct_median=float(np.median(pcts)),
                       outage_end_errs=",".join(f"{e:.0f}" for e in errs))
    nv = r[r.time_s < t_end_gnss]
    out["neg_speed_pct"] = float(100 * np.mean(nv.speed_mps < -0.5))
    out["nav_dr_pct"] = float(100 * np.mean(nv["mode"] == "NAV_DR"))
    out["reanchors"] = rep.attrs.get("reanchors", 0)
    out["realigns"] = rep.attrs.get("realigns", 0)
    out["reacq_held"] = rep.attrs.get("held", 0)
    out["turn_updates"] = rep.attrs.get("turn_updates", 0)
    # a_fwd vs GNSS acceleration (5 s windows)
    gg = nav[nav.gnss_fresh == 1]
    gg = gg[(gg.gnss_speed_mps.diff() != 0) | (gg.course_deg.diff() != 0)]
    gt, gv = gg.time_s.to_numpy() - GNSS_LAT_VEL_S, gg.gnss_speed_mps.to_numpy()   # measurement time
    keep = np.r_[True, np.diff(gt) > 0.5]
    gt, gv = gt[keep], gv[keep]
    I = np.cumsum(rep.a_fwd_mps2.to_numpy() * np.r_[0, np.diff(rep.time_s)])
    dv_g, dv_i = [], []
    for i in range(len(gt)):
        j = np.searchsorted(gt, gt[i] + 5)
        if j >= len(gt) or gt[j] - gt[i] > 6 or min(gv[i], gv[j]) < 1.5 or gt[i] < t_start:
            continue
        a, b = np.searchsorted(rep.time_s, [gt[i], gt[j]])
        if b >= len(I):
            continue
        dv_g.append(gv[j] - gv[i]); dv_i.append(I[b] - I[a])
    if len(dv_g) > 20:
        dv_g, dv_i = np.array(dv_g), np.array(dv_i)
        out["a_fwd_corr"] = float(np.corrcoef(dv_g, dv_i)[0, 1])
        out["a_fwd_gain"] = float(np.polyfit(dv_g, dv_i, 1)[0])
    return out


def main() -> int:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("navlog", type=Path)
    ap.add_argument("--imu", type=Path, default=None, help="imuframes .bin (default: from the navlog name)")
    ap.add_argument("--fixes", default="gnss,delay,ahrs,ekf,reacq,vlimit,bias,recent,still,turn,kpmove,norev")
    ap.add_argument("--outage-test", default=None,
                    help="P,L: ignore GNSS for L s every P s; 'log': the outages the logged run simulated")
    ap.add_argument("--start", type=float, default=None,
                    help="replay start (s from log start; default: after a short mount cal, else 6 s)")
    ap.add_argument("--out", type=Path, default=None)
    ap.add_argument("--kp-moving", type=float, default=AHRS_KP_MOVING, help="AHRS kp while moving (fix ahrs)")
    ap.add_argument("--ki", type=float, default=AHRS_KI, help="AHRS ki")
    ap.add_argument("--no-reinit", action="store_true", help="fix ahrs without the attitude-lost restart")
    ap.add_argument("--lat-pos", type=float, default=GNSS_LAT_POS_S, help="GNSS position latency, s (fix delay)")
    ap.add_argument("--lat-vel", type=float, default=GNSS_LAT_VEL_S, help="GNSS velocity latency, s (fix delay)")
    ap.add_argument("--along", default=AHRS_ALONG, choices=["ekf", "gnss", "none"])
    ap.add_argument("--tilt-leak", type=float, default=TILT_LEAK_S, help="fix tiltcomp: leak time constant, s")
    ap.add_argument("--agate", type=float, default=AHRS_AGATE_MPS2, help="fix agate: accel transient limit, m/s2")
    ap.add_argument("--rough-std", type=float, default=AHRS_ROUGH_ACC_STD, help="fix rough: accel std limit")
    ap.add_argument("--mount-corr", default=None, help="roll,pitch,yaw deg: extra mount rotation to try")
    ap.add_argument("--reacq-n", type=int, default=GNSS_REACQ_N, help="good fixes in a row to leave DR (fix reacq)")
    ap.add_argument("--reacq-hdop", type=float, default=GNSS_REACQ_HDOP, help="max HDOP of a good fix (fix reacq)")
    ap.add_argument("--vmax-margin", type=float, default=DR_VMAX_MARGIN, help="DR speed limit above the last GNSS speed, m/s")
    ap.add_argument("--vmax-rate", type=float, default=DR_VMAX_RATE, help="DR speed limit growth, m/s per s of DR")
    ap.add_argument("--vmin", type=float, default=DR_VMIN, help="DR lowest speed (reverse), m/s")
    ap.add_argument("--turn-w", type=float, default=TURN_W_MIN_DPS, help="fix turn: min yaw rate, dps")
    ap.add_argument("--turn-sigma", type=float, default=TURN_SIGMA, help="fix turn: speed sigma, m/s (+ rel * v)")
    ap.add_argument("--turn-rel", type=float, default=TURN_SIGMA_REL, help="fix turn: relative speed sigma")
    ap.add_argument("--turn-scale", type=float, default=TURN_SCALE, help="fix turn: scale on a_lat / w")
    ap.add_argument("--turn-acc-sigma", type=float, default=TURN_ACC_SIGMA, help="fix turn: lateral accel sigma, m/s2")
    ap.add_argument("--kpmove-always", action="store_true", help="fix kpmove: also while GNSS is used")
    ap.add_argument("--rw-ba", type=float, default=RW_BA, help="EKF ba random walk")
    ap.add_argument("--ba-lt", type=float, default=BA_LT_S, help="fix badr: long-term ba time constant, s")
    ap.add_argument("--out-tau", type=float, default=OUT_TAU_S, help="output smoothing time constant, s")
    ap.add_argument("--turn-always", action="store_true", help="fix turn: also while GNSS is used")
    ap.add_argument("--ref-lat", type=float, default=1.75,
                    help="latency of the GNSS positions used as the error reference, s (measured, not the filter's)")
    args = ap.parse_args()
    globals().update(AHRS_KP_MOVING=args.kp_moving, AHRS_KI=args.ki, GNSS_LAT_POS_S=args.lat_pos,
                     GNSS_LAT_VEL_S=args.lat_vel, AHRS_ALONG=args.along,
                     GNSS_REACQ_N=args.reacq_n, GNSS_REACQ_HDOP=args.reacq_hdop, DR_VMAX_MARGIN=args.vmax_margin,
                     DR_VMAX_RATE=args.vmax_rate, DR_VMIN=args.vmin)
    globals()["AHRS_ROUGH_ACC_STD"] = args.rough_std
    globals()["AHRS_AGATE_MPS2"] = args.agate
    globals()["TILT_LEAK_S"] = args.tilt_leak
    globals().update(TURN_W_MIN_DPS=args.turn_w, TURN_SIGMA=args.turn_sigma, TURN_SIGMA_REL=args.turn_rel,
                     TURN_SCALE=args.turn_scale, TURN_ACC_SIGMA=args.turn_acc_sigma, TURN_ALWAYS=args.turn_always, KPMOVE_DR_ONLY=not args.kpmove_always,
                     RW_BA=args.rw_ba, BA_LT_S=args.ba_lt, OUT_TAU_S=args.out_tau)
    if args.mount_corr:
        globals()["MOUNT_CORR"] = tuple(float(x) for x in args.mount_corr.split(","))
    if args.no_reinit:
        globals()["AHRS_REINIT_TILT_DEG"] = 999.0

    nav = pd.read_csv(args.navlog)
    imu = args.imu or args.navlog.with_name(args.navlog.name.replace("navlog_", "imuframes_")).with_suffix(".bin")
    frames = load_frames(imu)
    t0 = nav.time_s.iloc[0]
    if args.start is not None:
        t_start = t0 + args.start
    else:
        # after a mount calibration done at the start; a calibration that ran on while driving
        # (2026-12-12 18-58-45: 15 min until its timeout) changed nothing, so start at the log start
        mc = nav[nav.get("mountcal_step", pd.Series(0, index=nav.index)) > 0]
        short_cal = len(mc) and mc.time_s.max() - mc.time_s.min() < 120.0
        t_start = (mc.time_s.max() + 1.0) if short_cal else t0 + 6.0
    fixes = set() if args.fixes == "none" else set(args.fixes.split(","))
    if args.outage_test == "log":
        outage = ("log", nav.time_s.to_numpy(), nav.outage_sim.to_numpy(int))
    else:
        outage = tuple(int(x) for x in args.outage_test.split(",")) if args.outage_test else None
    rep = run(frames, nav, fixes, outage, t_start)
    out = args.out or args.navlog.with_name(args.navlog.stem + "_replay_" + (args.fixes.replace(",", "+")) + ".csv")
    rep.to_csv(out, index=False, float_format="%.6f")
    print(f"fixes: {sorted(fixes) or 'none'}; outage test: {args.outage_test}; wrote {out}")
    for k, v in metrics(rep, nav, t_start, args.ref_lat).items():
        print(f"  {k:26s} {v:.3f}" if isinstance(v, float) else f"  {k:26s} {v}")
    return 0


if __name__ == "__main__":
    sys.exit(main())
