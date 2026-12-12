#!/usr/bin/env python3
"""IMU mount correction from an ordinary drive (no calibration manoeuvre).

The in-vehicle mount calibration needs a firm straight pull-away for its yaw (step 3), which
is easy to miss (2026-12-12: "forward acceleration too small (0.43 m/s^2)"). A normal drive
with GNSS gives the same information many hundred times over:

  every GNSS epoch interval (speed > 2 m/s), the mean vehicle-frame specific force must be
      a_x = dv/dt              (forward acceleration, from the GNSS speed)
      a_y = v * yaw_rate       (centripetal, FLU: + for a left turn)
  plus gravity. A yaw misalignment shows up as forward acceleration on y and centripetal
  acceleration on x; a pitch / roll error as a constant offset on x / y.

The offsets also contain the mean road slope of the drive and the accelerometer bias. The
slope is removed using the GNSS altitude; what remains (mount pitch plus accelerometer bias)
is what the DR needs removed anyway.

Usage:
  python tools/mount_from_drive.py platform/pi/nav_logs/navlog_<stamp>.csv [more navlogs] \\
         --mount-file imu_mount.txt --out imu_mount_new.txt
  (imu_mount.txt: the file the drive was recorded with, from /home/sijeo/dr_vehicle/)

Then copy imu_mount_new.txt over /home/sijeo/dr_vehicle/imu_mount.txt and restart the app.
Check with a second drive: the residual should be within ~0.5 deg.
"""
from __future__ import annotations

import argparse
import math
import sys
from pathlib import Path

import numpy as np
import pandas as pd

sys.path.insert(0, str(Path(__file__).resolve().parent))
from replay_dr import load_frames, mount_corr_matrix, mount_from_frames  # noqa: E402

TAG = "imu_mount_R_bv_v1"          # IMU_MOUNT_FILE_TAG (test_app/imu_mount.h)
MIN_SPEED = 2.0                     # m/s at both ends of an interval
MIN_INTERVALS = 200


def read_mount(path: Path) -> np.ndarray:
    tok = path.read_text().split()
    if len(tok) < 10 or tok[0] != TAG:
        raise SystemExit(f"{path}: not an {TAG} file")
    return np.array([float(x) for x in tok[1:10]]).reshape(3, 3)


def write_mount(path: Path, R: np.ndarray) -> None:
    path.write_text(TAG + "\n" + "\n".join(" ".join(f"{v:.7f}" for v in row) for row in R) + "\n")


def intervals(frames: pd.DataFrame, nav: pd.DataFrame, lat_vel: float, D=np.eye(3)):
    """Per GNSS velocity epoch interval: IMU mean accel (vehicle frame, rotated by D), GNSS dv/dt,
    centripetal v*w, altitude change and distance."""
    t = frames.t.to_numpy()
    av = frames[["acc_unf_x_mps2", "acc_unf_y_mps2", "acc_unf_z_mps2"]].to_numpy() @ D.T
    gv = frames[["gyro_unf_x_dps", "gyro_unf_y_dps", "gyro_unf_z_dps"]].to_numpy() @ D.T
    rest = frames.gyro_norm_filt_dps.to_numpy() < 0.5
    wz = np.deg2rad(gv[:, 2] - (np.median(gv[rest, 2]) if rest.sum() > 100 else 0.0))
    g = nav[nav.gnss_fresh == 1]
    g = g[(g.gnss_speed_mps.diff() != 0) | (g.course_deg.diff() != 0)]
    tg = g.time_s.to_numpy() - lat_vel
    vg = g.gnss_speed_mps.to_numpy()
    alt = g.alt_m.to_numpy() if "alt_m" in g else np.full(len(g), np.nan)
    ok = (np.diff(tg) < 1.5) & (np.minimum(vg[1:], vg[:-1]) > MIN_SPEED) & (tg[1:] < t[-1]) & (tg[:-1] > t[0])
    t0, t1 = tg[:-1][ok], tg[1:][ok]
    dv = (np.diff(vg) / np.diff(tg))[ok]
    vm = (0.5 * (vg[1:] + vg[:-1]))[ok]
    dalt = np.diff(alt)[ok]
    ci = np.cumsum(np.r_[np.zeros((1, 3)), 0.5 * (av[1:] + av[:-1]) * np.diff(t)[:, None]], axis=0)
    cw = np.cumsum(np.r_[0, 0.5 * (wz[1:] + wz[:-1]) * np.diff(t)])

    def mean(c):
        return (np.interp(t1, t, c) - np.interp(t0, t, c)) / (t1 - t0)
    a = np.c_[mean(ci[:, 0]), mean(ci[:, 1]), mean(ci[:, 2])]
    return dict(dv=dv, cen=vm * mean(cw), a=a, dalt=dalt, dist=vm * (t1 - t0))


def solve(iv) -> dict:
    """Correction (roll, pitch, yaw deg, applied as D = Rz Ry Rx to vehicle vectors) that makes
    a_x = dv/dt and a_y = v*w with no offsets beyond the road slope."""
    X = np.c_[iv["dv"], iv["cen"], np.ones_like(iv["dv"])]
    cx, rx, *_ = np.linalg.lstsq(X, iv["a"][:, 0], rcond=None)
    cy, ry, *_ = np.linalg.lstsq(X, iv["a"][:, 1], rcond=None)
    g = float(np.mean(iv["a"][:, 2]))
    yaw_err = math.degrees(math.atan2(cy[0] - cx[1], cx[0] + cy[1]))
    slope = math.degrees(math.atan2(np.nansum(iv["dalt"]), np.sum(iv["dist"]))) if np.isfinite(iv["dalt"]).any() else 0.0
    pitch_off = math.degrees(math.atan2(cx[2], g))
    roll_off = math.degrees(math.atan2(cy[2], g))
    # standard errors from the residuals (each interval ~ independent)
    n = len(iv["dv"])
    sx = math.sqrt(float(rx[0]) / max(n - 3, 1)) if len(rx) else float("nan")
    cov = np.linalg.inv(X.T @ X)
    se_yaw = math.degrees(sx * math.sqrt(cov[0, 0] + cov[1, 1]) / 2)
    se_off = math.degrees(sx * math.sqrt(cov[2, 2]) / g)
    return dict(n=n, yaw_err=yaw_err, pitch_off=pitch_off, roll_off=roll_off, slope=slope,
                gain_fwd=cx[0], gain_cen=cy[1], se_yaw=se_yaw, se_off=se_off,
                corr=(roll_off, -(pitch_off - slope), -yaw_err),
                excite=(float(np.std(iv["dv"])), float(np.std(iv["cen"]))))


def main() -> int:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("navlog", type=Path, nargs="+", help="one or more drives recorded with the same mount file")
    ap.add_argument("--mount-file", type=Path, default=None,
                    help="imu_mount.txt the drive was recorded with (default: estimated from the log)")
    ap.add_argument("--out", type=Path, default=None, help="write the corrected mount file here")
    ap.add_argument("--lat-vel", type=float, default=3.0, help="GNSS speed latency, s (plot_dr_log.py prints it)")
    ap.add_argument("--yaw-only", action="store_true", help="correct the yaw only (keep roll / pitch)")
    args = ap.parse_args()

    logs = []
    for p in args.navlog:
        imu = p.with_name(p.name.replace("navlog_", "imuframes_")).with_suffix(".bin")
        logs.append((load_frames(imu), pd.read_csv(p)))

    def pooled(D=np.eye(3)):
        parts = [intervals(f, n, args.lat_vel, D) for f, n in logs]
        return {k: np.concatenate([q[k] for q in parts]) for k in parts[0]}
    iv = pooled()
    if len(iv["dv"]) < MIN_INTERVALS:
        print(f"only {len(iv['dv'])} usable 1 s intervals above {MIN_SPEED} m/s (need {MIN_INTERVALS}): drive longer")
        return 1
    s = solve(iv)
    print(f"{s['n']} intervals; excitation: dv/dt std {s['excite'][0]:.2f} m/s2, centripetal std {s['excite'][1]:.2f} m/s2")
    print(f"accel gains vs GNSS: forward {s['gain_fwd']:.3f}, centripetal {s['gain_cen']:.3f}")
    print(f"mount residual: yaw {s['yaw_err']:+.2f} deg (+-{s['se_yaw']:.2f}), "
          f"x offset {s['pitch_off']:+.2f} deg (mean road slope {s['slope']:+.2f}), y offset {s['roll_off']:+.2f} deg "
          f"(+-{s['se_off']:.2f})")
    roll, pitch, yaw = s["corr"]
    if args.yaw_only:
        roll = pitch = 0.0
    D = mount_corr_matrix(roll, pitch, yaw)
    check = solve(pooled(D))
    print(f"correction: roll {roll:+.2f} pitch {pitch:+.2f} yaw {yaw:+.2f} deg -> residual after it: "
          f"yaw {check['yaw_err']:+.2f}, x {check['pitch_off'] - check['slope']:+.2f}, y {check['roll_off']:+.2f} deg")
    if max(abs(roll), abs(pitch), abs(yaw)) < 0.3:
        print("mount is already within 0.3 deg: no change needed")
    if args.out:
        if args.mount_file:
            R0 = read_mount(args.mount_file)
        else:
            R0 = mount_from_frames(logs[0][0])
            print("(no --mount-file: the recorded mount was estimated from the log's sensor/vehicle gyro, ~0.1 deg)")
        write_mount(args.out, D @ R0)
        print(f"wrote {args.out}")
    return 0


if __name__ == "__main__":
    sys.exit(main())
