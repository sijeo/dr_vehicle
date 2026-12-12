#!/usr/bin/env python3
"""Analyse a navlog_*.csv written by dr_dead_reckoning_app (platform/pi).

Answers "is the dead reckoning working?":
  * summary: duration, distance, time in each mode, GNSS usage, stops (ZUPT/ZARU),
    final bias estimates (yaw-rate bias in deg/min, accel bias, yaw scale)
  * every GNSS outage (simulated with --outage-test, or real): duration,
    distance driven, DR error at the end of the outage, error as % of distance
  * plots (PNG): track, error vs time, speed, heading, biases, mode timeline
  * KML with GNSS fixes (green), EKF in NAV_GNSS (blue) and EKF in NAV_DR (orange);
    open in Google Earth, or Google My Maps (mymaps.google.com -> Create -> Import)

Usage:
  python tools/plot_dr_log.py navlog_2026-11-05_10-00-00.csv            # PNGs + KML next to the CSV
  python tools/plot_dr_log.py navlog.csv --show                        # also open the plot windows
  python tools/plot_dr_log.py navlog.csv --out results/run1

What good looks like (road vehicle, this IMU):
  * outage error grows smoothly and stays within ~2-3 % of the distance driven
    for 30 s outages; heading error at the end of an outage < ~1 deg
  * bg settles (|bg| < ~0.01 deg/s) and stays put; it should not jump at stops
  * no repeated re-anchoring (snap_applied) while GNSS is good
"""
from __future__ import annotations

import argparse
import math
import sys
from pathlib import Path

import numpy as np
import pandas as pd

# Validated categorical slots 1-3 (dataviz reference palette) + ink.
C1, C2, C3, INK2, GRID = "#2a78d6", "#eb6834", "#1baf7a", "#52514e", "#e4e3df"


def segments(mask: np.ndarray):
    """(start, end) index pairs of runs where mask is True (end inclusive)."""
    m = np.r_[False, mask.astype(bool), False]
    d = np.diff(m.astype(int))
    return list(zip(np.where(d == 1)[0], np.where(d == -1)[0] - 1))


def analyse(df: pd.DataFrame) -> dict:
    t = df["time_s"].to_numpy(float)
    dt = np.r_[0.0, np.diff(t)]
    speed = df["speed_mps"].to_numpy(float)
    aligned = df["mode"].isin(["NAV_GNSS", "NAV_DR"]).to_numpy()
    out = {"duration_s": t[-1] - t[0] if len(t) else 0.0,
           "distance_m": float(np.nansum(np.abs(speed) * dt * aligned))}
    out["modes_pct"] = (df["mode"].value_counts(normalize=True) * 100).round(1).to_dict()
    out["gnss_pos_used"] = int(df.get("gnss_used_pos", pd.Series(dtype=int)).sum())
    out["gnss_rejects"] = int(df.get("gnss_reject", pd.Series(dtype=int)).sum())
    out["reanchors"] = int(df.get("snap_applied", pd.Series(dtype=int)).sum())
    zupt = df.get("zupt_active", pd.Series(0, index=df.index)).to_numpy(int).astype(bool)
    out["stopped_s"] = float(np.sum(dt[zupt]))
    out["stops"] = len(segments(zupt))
    last = df[aligned].tail(1)
    if len(last):
        out["bg_deg_per_min"] = float(last["bg_dps"].iloc[0] * 60)
        out["ba_mps2"] = float(last["ba_mps2"].iloc[0])
        out["sg"] = float(last["sg"].iloc[0])

    # outages: simulated (outage_sim) or real (aligned, outage_s > 2)
    sim = df.get("outage_sim", pd.Series(0, index=df.index)).to_numpy(int).astype(bool)
    real = aligned & (df["outage_s"].to_numpy(float) > 2.0) & ~sim
    rows = []
    for kind, mask in (("simulated", sim & aligned), ("real", real)):
        for a, b in segments(mask):
            if t[b] - t[a] < 3.0:
                continue
            dist = float(np.nansum(np.abs(speed[a:b + 1]) * dt[a:b + 1]))
            # error at the end: the last row in the segment with a valid GNSS reference
            seg = df.iloc[a:b + 1]
            seg = seg[np.isfinite(seg["err_H"])]
            if not len(seg):
                continue
            err = float(seg["err_H"].iloc[-1])
            hdg_err = np.nan
            mv = seg[seg["gnss_speed_mps"] > 3.0]
            if len(mv):
                h = mv["heading_cog_deg"].iloc[-1] - mv["course_deg"].iloc[-1]
                hdg_err = (h + 180.0) % 360.0 - 180.0
            rows.append(dict(kind=kind, t_start=t[a] - t[0], duration_s=t[b] - t[a], distance_m=dist,
                             end_err_m=err, err_pct=100 * err / dist if dist > 20 else np.nan,
                             heading_err_deg=hdg_err))
    out["outages"] = pd.DataFrame(rows)
    return out


def estimate_gnss_latency(df: pd.DataFrame, window_s: float = 3.0) -> dict:
    """GNSS latency against the IMU, from the navlog alone.

    Heading change over a window from the gyro (w_up_dps) is compared with the change of
    (a) the GNSS course (speed/course latency) and (b) the course of the GNSS position steps
    (position latency), for lags 0..6 s; the lag with the best correlation is the latency.
    The app's --gnss-vel-latency / --gnss-latency should match these."""
    need = {"w_up_dps", "course_deg", "gnss_E", "gnss_N", "gnss_fresh", "gnss_speed_mps"}
    if not need <= set(df.columns):
        return {}
    t = df["time_s"].to_numpy(float)
    dt = np.r_[0.0, np.diff(t)]
    dt[(dt > 0.5) | (dt < 0)] = 0.0
    yaw = np.cumsum(np.nan_to_num(df["w_up_dps"].to_numpy(float)) * dt)      # deg, + = left (CCW)
    g = df[df["gnss_fresh"] == 1]
    gt = g["time_s"].to_numpy(float)
    if len(gt) < 100:
        return {}
    first = np.r_[True, np.diff(gt) > 0.5]                 # first update of an epoch: speed/course
    lags = np.arange(0.0, 6.01, 0.25)
    out = {}

    def best(tc, course_unwrapped_deg, moving):
        ref = -(course_unwrapped_deg - np.interp(tc - window_s, tc, course_unwrapped_deg))  # compass -> CCW
        ok = moving & (tc - window_s > tc[0])
        if ok.sum() < 50:
            return None
        cs = []
        for lag in lags:
            imu = np.interp(tc - lag, t, yaw) - np.interp(tc - lag - window_s, t, yaw)
            cs.append(np.corrcoef(imu[ok], ref[ok])[0, 1])
        k = int(np.nanargmax(cs))
        return float(lags[k]), float(cs[k])

    tv = gt[first]
    sv = g["gnss_speed_mps"].to_numpy(float)[first]
    cv = np.degrees(np.unwrap(np.radians(g["course_deg"].to_numpy(float)[first])))
    r = best(tv, cv, (sv > 4.0) & (np.interp(tv - window_s, tv, sv) > 4.0))
    if r:
        out["vel_latency_s"], out["vel_corr"] = r
    e, n = g["gnss_E"].to_numpy(float), g["gnss_N"].to_numpy(float)
    step = np.r_[np.inf, np.hypot(np.diff(e), np.diff(n))]
    newpos = np.isfinite(step) & (step > 0.5)              # positions that moved (new epoch)
    tp, ep, np_ = gt[newpos], e[newpos], n[newpos]
    if len(tp) > 60:
        hd = np.degrees(np.unwrap(np.arctan2(np.diff(np_), np.diff(ep))))
        tm = 0.5 * (tp[1:] + tp[:-1])
        sp = np.hypot(np.diff(ep), np.diff(np_)) / np.maximum(np.diff(tp), 1e-3)
        r = best(tm, -hd, (sp > 4.0) & (np.diff(tp) < 1.5))   # ENU angle -> compass-like sign
        if r:
            out["pos_latency_s"], out["pos_corr"] = r
    return out


def plot(df: pd.DataFrame, res: dict, out_base: Path, show: bool) -> list[Path]:
    import matplotlib
    if not show:
        matplotlib.use("Agg")
    import matplotlib.pyplot as plt

    t = df["time_s"].to_numpy(float) - df["time_s"].iloc[0]
    sim = df.get("outage_sim", pd.Series(0, index=df.index)).to_numpy(int).astype(bool)
    outage = sim | (df["outage_s"].to_numpy(float) > 2.0)
    files = []

    def style(ax, title, ylab):
        ax.set_title(title, loc="left", fontsize=10)
        ax.set_ylabel(ylab, color=INK2)
        ax.grid(True, color=GRID)
        for a, b in segments(outage):
            ax.axvspan(t[a], t[b], color="#f3d9cc", lw=0, zorder=0)

    # 1) track
    fig, ax = plt.subplots(figsize=(8, 8))
    g = df[np.isfinite(df["gnss_E"])]
    ax.plot(g["gnss_E"], g["gnss_N"], ".", ms=2, color=C3, label="GNSS fixes")
    for k, (a, b) in enumerate(segments(df["mode"].to_numpy() == "NAV_GNSS")):
        seg = df.iloc[a:min(b + 2, len(df))]
        ax.plot(seg["E"], seg["N"], "-", lw=1.5, color=C1, label="EKF, NAV_GNSS" if k == 0 else None)
    for k, (a, b) in enumerate(segments(df["mode"].to_numpy() == "NAV_DR")):
        seg = df.iloc[a:min(b + 2, len(df))]
        ax.plot(seg["E"], seg["N"], "-", lw=2.5, color=C2, label="EKF, NAV_DR (dead reckoning)" if k == 0 else None)
    ax.set_aspect("equal"); ax.set_xlabel("East [m]"); ax.set_ylabel("North [m]")
    ax.set_title("Track", loc="left"); ax.grid(True, color=GRID); ax.legend()
    files.append(out_base.with_name(out_base.name + "_track.png")); fig.savefig(files[-1], dpi=120)

    # 2) time series
    fig, axs = plt.subplots(5, 1, figsize=(12, 13), sharex=True)
    axs[0].plot(t, df["err_H"], color=C1, lw=1)
    style(axs[0], "Horizontal DR - GNSS difference (shaded: GNSS outage)", "m")
    axs[1].plot(t, df["gnss_speed_mps"], ".", ms=2, color=INK2, label="GNSS")
    axs[1].plot(t, df["speed_mps"], color=C1, lw=1, label="DR")
    style(axs[1], "Speed", "m/s"); axs[1].legend(loc="upper right", frameon=False)
    mv = df["gnss_speed_mps"] > 3.0
    hdg = df["heading_cog_deg"].to_numpy(float).copy()
    hdg[1:][np.abs(np.diff(hdg)) > 180.0] = np.nan          # break the line at the 0/360 wrap
    axs[2].plot(t[mv], df["course_deg"][mv], ".", ms=2, color=INK2, label="GNSS course")
    axs[2].plot(t, hdg, color=C1, lw=1, label="DR heading")
    style(axs[2], "Heading (compass, deg)", "deg"); axs[2].legend(loc="upper right", frameon=False)
    axs[3].plot(t, df["bg_dps"] * 60, color=C1, lw=1.2, label="yaw-rate bias [deg/min]")
    axs[3].plot(t, df["ba_mps2"] * 10, color=C2, lw=1.2, label="accel bias [x10 m/s²]")
    axs[3].plot(t, df["sg"] * 100, color=C3, lw=1.2, label="yaw scale error [%]")
    style(axs[3], "Estimated sensor errors", "-"); axs[3].legend(loc="upper right", frameon=False)
    modes = ["INIT", "WAIT_GNSS", "ALIGNING", "NAV_DR", "NAV_GNSS"]
    axs[4].plot(t, df["mode"].map({m: i for i, m in enumerate(modes)}), color=C1, lw=1.2, drawstyle="steps-post")
    zupt = df.get("zupt_active", pd.Series(0, index=df.index)).to_numpy(int)
    axs[4].fill_between(t, -0.5, -0.5 + 0.4 * zupt, step="post", color=C3, alpha=0.6, label="stopped (ZUPT/ZARU)")
    axs[4].set_yticks(range(len(modes))); axs[4].set_yticklabels(modes)
    style(axs[4], "Mode", ""); axs[4].legend(loc="upper right", frameon=False); axs[4].set_xlabel("time [s]")
    fig.tight_layout()
    files.append(out_base.with_name(out_base.name + "_timeseries.png")); fig.savefig(files[-1], dpi=110)

    # 3) outage error vs distance
    o = res["outages"]
    if len(o):
        fig, ax = plt.subplots(figsize=(7, 5))
        for kind, col in (("simulated", C1), ("real", C2)):
            s = o[o.kind == kind]
            if len(s):
                ax.plot(s["distance_m"], s["end_err_m"], "o", color=col, label=f"{kind} outages")
        xs = np.linspace(0, max(10.0, o["distance_m"].max()), 50)
        ax.plot(xs, 0.02 * xs, "--", color=INK2, lw=1, label="2 % of distance")
        ax.set_xlabel("distance driven during the outage [m]"); ax.set_ylabel("DR error at the end [m]")
        ax.set_title("DR error after GNSS outages", loc="left"); ax.grid(True, color=GRID); ax.legend()
        files.append(out_base.with_name(out_base.name + "_outages.png")); fig.savefig(files[-1], dpi=120)
    if show:
        plt.show()
    return files


def _hex_to_kml(c: str, alpha: str = "ff") -> str:
    """'#rrggbb' -> KML 'aabbggrr'."""
    return alpha + c[5:7] + c[3:5] + c[1:3]


def write_kml(df: pd.DataFrame, path: Path) -> None:
    """KML for Google Earth / Google My Maps (Import) with three colours:
      green  = raw GNSS fixes (the reference)
      blue   = EKF solution while GNSS-aided (mode NAV_GNSS)
      orange = EKF solution in pure dead reckoning (mode NAV_DR)
    plus a pin at the end of every NAV_DR stretch with its duration and DR - GNSS error.
    """
    t = df["time_s"].to_numpy(float)

    def coords(lat, lon):
        ok = np.isfinite(lat) & np.isfinite(lon)
        return " ".join(f"{b:.7f},{a:.7f},0" for a, b in zip(lat[ok], lon[ok]))

    def line(name, style, lat, lon, desc=""):
        c = coords(lat, lon)
        if c.count(" ") < 1:            # need at least 2 points
            return ""
        return (f"<Placemark><name>{name}</name><description>{desc}</description><styleUrl>#{style}</styleUrl>"
                f"<LineString><tessellate>1</tessellate><coordinates>{c}</coordinates></LineString></Placemark>\n")

    # --- GNSS: fresh, accepted fixes; split where fixes stop for > 2 s so gaps are not bridged
    gm = np.isfinite(df["lat_deg"].to_numpy(float))
    if "gnss_fresh" in df:
        gm &= df["gnss_fresh"].to_numpy(int) == 1
    if "gnss_reject" in df:
        gm &= df["gnss_reject"].to_numpy(int) == 0
    gi = np.where(gm)[0]
    gnss_kml = ""
    if len(gi):
        breaks = np.where(np.diff(t[gi]) > 2.0)[0] + 1
        for k, idx in enumerate(np.split(gi, breaks)):
            gnss_kml += line(f"GNSS {k + 1}", "gnss", df["lat_deg"].to_numpy(float)[idx],
                             df["lon_deg"].to_numpy(float)[idx])

    # --- EKF solution, one line per contiguous NAV_GNSS / NAV_DR stretch
    mode = df["mode"].to_numpy()
    lat, lon = df["ekf_lat"].to_numpy(float), df["ekf_lon"].to_numpy(float)
    err = df["err_H"].to_numpy(float) if "err_H" in df else np.full(len(df), np.nan)
    ekf_kml = {"NAV_GNSS": "", "NAV_DR": ""}
    pins = ""
    for m in ekf_kml:
        for a, b in segments(mode == m):
            b2 = min(b + 1, len(df) - 1)   # include the next row so the coloured pieces join up
            dur = t[b] - t[a]
            desc = f"t = {t[a] - t[0]:.0f} - {t[b] - t[0]:.0f} s ({dur:.1f} s)"
            if m == "NAV_DR":
                e = err[a:b + 1]
                e = e[np.isfinite(e)]
                if len(e):
                    desc += f", DR - GNSS error at end {e[-1]:.1f} m, max {e.max():.1f} m"
                if dur >= 2.0 and np.isfinite(lat[b]) and np.isfinite(lon[b]):
                    pins += (f"<Placemark><name>DR {dur:.0f} s</name><description>{desc}</description>"
                             f"<styleUrl>#pin</styleUrl><Point><coordinates>{lon[b]:.7f},{lat[b]:.7f},0"
                             f"</coordinates></Point></Placemark>\n")
            ekf_kml[m] += line(f"{m} @ {t[a] - t[0]:.0f} s", "drnav" if m == "NAV_DR" else "gnssnav",
                               lat[a:b2 + 1], lon[a:b2 + 1], desc)

    kml = f"""<?xml version="1.0" encoding="UTF-8"?>
<kml xmlns="http://www.opengis.net/kml/2.2"><Document><name>{path.stem}</name>
<Style id="gnss"><LineStyle><color>{_hex_to_kml(C3)}</color><width>2</width></LineStyle></Style>
<Style id="gnssnav"><LineStyle><color>{_hex_to_kml(C1)}</color><width>3</width></LineStyle></Style>
<Style id="drnav"><LineStyle><color>{_hex_to_kml(C2)}</color><width>4</width></LineStyle></Style>
<Style id="pin"><IconStyle><color>{_hex_to_kml(C2)}</color><scale>0.8</scale>
<Icon><href>http://maps.google.com/mapfiles/kml/shapes/placemark_circle.png</href></Icon></IconStyle></Style>
<Folder><name>GNSS fixes (green)</name>
{gnss_kml}</Folder>
<Folder><name>EKF in NAV_GNSS (blue)</name>
{ekf_kml['NAV_GNSS']}</Folder>
<Folder><name>EKF in NAV_DR (orange)</name>
{ekf_kml['NAV_DR']}</Folder>
<Folder><name>End of each NAV_DR stretch (error)</name>
{pins}</Folder>
</Document></kml>"""
    path.write_text(kml, encoding="utf-8")


def main() -> int:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("navlog", type=Path)
    ap.add_argument("--out", type=Path, default=None, help="output prefix (default: next to the CSV)")
    ap.add_argument("--show", action="store_true")
    args = ap.parse_args()

    df = pd.read_csv(args.navlog)
    if "time_s" not in df or "mode" not in df:
        print("not a dr_dead_reckoning_app navlog (missing time_s/mode)", file=sys.stderr)
        return 2
    res = analyse(df)
    base = args.out or args.navlog.with_suffix("")
    base.parent.mkdir(parents=True, exist_ok=True)

    print(f"duration {res['duration_s'] / 60:.1f} min, distance {res['distance_m'] / 1000:.2f} km (navigating)")
    print("time in modes [%]:", res["modes_pct"])
    print(f"GNSS positions used {res['gnss_pos_used']}, rejected {res['gnss_rejects']}, re-anchors {res['reanchors']}")
    print(f"stops: {res['stops']} ({res['stopped_s']:.0f} s with ZUPT/ZARU)")
    if "bg_deg_per_min" in res:
        print(f"final estimates: yaw-rate bias {res['bg_deg_per_min']:+.3f} deg/min, "
              f"accel bias {res['ba_mps2']:+.3f} m/s², yaw scale {100 * res['sg']:+.2f} %")
    o = res["outages"]
    if len(o):
        print("\nGNSS outages:")
        print(o.round({"t_start": 0, "duration_s": 1, "distance_m": 0, "end_err_m": 2, "err_pct": 2,
                       "heading_err_deg": 2}).to_string(index=False))
        sim = o[o.kind == "simulated"]
        if len(sim):
            print(f"\nsimulated outages: median error {sim.end_err_m.median():.2f} m, "
                  f"worst {sim.end_err_m.max():.2f} m, median {sim.err_pct.median():.2f} % of distance")
    else:
        print("\nno GNSS outages in this log (use --outage-test on the DR app to measure DR accuracy)")

    lat = estimate_gnss_latency(df)
    if lat:
        print("\nGNSS latency vs IMU (heading-change cross-correlation; app: --gnss-latency / --gnss-vel-latency):")
        if "pos_latency_s" in lat:
            print(f"  position     {lat['pos_latency_s']:.2f} s (corr {lat['pos_corr']:.2f})")
        if "vel_latency_s" in lat:
            print(f"  speed/course {lat['vel_latency_s']:.2f} s (corr {lat['vel_corr']:.2f})")
        if max(lat.get("pos_latency_s", 0), lat.get("vel_latency_s", 0)) > 1.0:
            print("  > 1 s is abnormal for a NEO-6M (~0.1-0.3 s): check the UART baud vs the receiver's message load")

    files = plot(df, res, base, args.show)
    kml = base.with_name(base.name + "_tracks.kml")
    write_kml(df, kml)
    print("\nwrote:", *[str(f) for f in files + [kml]], sep="\n  ")
    return 0


if __name__ == "__main__":
    sys.exit(main())
