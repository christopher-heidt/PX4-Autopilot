#!/usr/bin/env python3
"""Evaluation of sicherheitskonzept_gazebo_test.py: did the safety concept clear the faults?

Per run (ULog, ground truth of Gazebo):
  dauer      how long the fault was active [s] (10 s = ran to the end, less = cleared early)
  ausloeser  safety concept trigger bits (TRIGGER_* in SafetyMonitor.hpp)
  ab_s       time from fault start to the safety reaction [s]
  tilt/gier  max tilt [deg] and max |yaw rate| [deg/s] from fault start to +30 s
  hoehe      altitude loss [m] (altitude at fault start minus minimum)
  absturz    altitude < 0.5 m or disarm before the land command
  erholt     last 5 s of the window: p95 tilt < 15 deg, |altitude error| < 1 m, |yaw rate| < 30 deg/s

Usage: python3 auswertung_sicherheitskonzept.py <batch folder> [--md out.md]
"""

from __future__ import annotations

import argparse
import json
import math
import sys
from pathlib import Path

import numpy as np
from pyulog import ULog

TRIGGERS = {1 << 0: "Reset", 1 << 1: "Neigung", 1 << 2: "Lagefehler", 1 << 3: "Ratenfehler",
            1 << 4: "Geschw.", 1 << 5: "PX4-Failsafe", 1 << 6: "RC-Verlust", 1 << 7: "Batterie",
            1 << 8: "Sticks", 1 << 9: "Ref-Neigung", 1 << 10: "Sinkrate"}


def topic(u: ULog, name: str):
    for d in u.data_list:
        if d.name == name and d.multi_id == 0:
            return d.data
    return None


def decode(bits: int) -> str:
    return "+".join(n for b, n in TRIGGERS.items() if bits & b) or "-"


def evaluate(run_dir: Path) -> dict | None:
    info = json.loads((run_dir / "run.json").read_text())
    row = {"lauf": run_dir.name, "gruppe": info.get("group")}
    rej = info.get("rejected") or []
    row["gesperrt"] = (f"{sum(r['rejected'] for r in rej)}/{len(rej)}" if rej else "")
    ulg = run_dir / "flight.ulg"
    if not ulg.exists():
        row["fehler"] = info.get("error", "keine ULog")
        return row
    u = ULog(str(ulg))
    fis = topic(u, "fault_injection_state")
    if fis is None:
        row["fehler"] = "kein fault_injection_state"
        return row
    t = fis["timestamp"] / 1e6
    mask = ((fis["motor_active_mask"] != 0)
            | (np.abs(fis["gyro_bias[0]"]) + np.abs(fis["gyro_bias[1]"]) + np.abs(fis["gyro_bias[2]"]) > 0)
            | (fis["battery_leak_resistance_ohm"] > 0)).astype(int)
    on = np.nonzero(mask)[0]
    if len(on) == 0:
        row["fehler"] = "Fehler nie aktiv (abgelehnt?)"
        return row
    t_on = t[on[0]]
    off = np.nonzero((t > t_on) & (mask == 0))[0]
    t_off = t[off[0]] if len(off) else math.nan
    row["dauer"] = t_off - t_on
    trig = fis["safety_triggers"]
    after = np.nonzero((t >= t_on) & (trig != 0))[0]
    row["ausloeser"] = decode(int(trig[after[0]])) if len(after) else "-"
    row["ab_s"] = (t[after[0]] - t_on) if len(after) else math.nan
    row["kill"] = bool(np.any(fis["safety_abort"][t >= t_on] != 0))

    win = (t_on, t_on + 30.0)
    att = topic(u, "vehicle_attitude_groundtruth")
    ta = att["timestamp"] / 1e6
    q0, q1, q2 = att["q[0]"], att["q[1]"], att["q[2]"]
    q3 = att["q[3]"]
    tilt = np.degrees(np.arccos(np.clip(1 - 2 * (q1 ** 2 + q2 ** 2), -1, 1)))
    sel = (ta >= win[0]) & (ta <= win[1])
    row["tilt"] = float(tilt[sel].max())
    rate = topic(u, "vehicle_angular_velocity_groundtruth")
    tr = rate["timestamp"] / 1e6
    yaw = np.degrees(rate["xyz[2]"])
    selr = (tr >= win[0]) & (tr <= win[1])
    row["gier"] = float(np.abs(yaw[selr]).max())
    pos = topic(u, "vehicle_local_position_groundtruth")
    tp = pos["timestamp"] / 1e6
    alt = -pos["z"]
    alt0 = float(np.interp(t_on, tp, alt))
    selp = (tp >= win[0]) & (tp <= win[1])
    row["hoehe"] = alt0 - float(alt[selp].min())
    land_t = math.inf
    vc = topic(u, "vehicle_command")
    if vc is not None:
        land = vc["timestamp"][vc["command"] == 21] / 1e6  # NAV_LAND
        land = land[land > t_on]
        land_t = land[0] if len(land) else math.inf
    st = topic(u, "vehicle_status")
    disarm = st["timestamp"][(st["arming_state"] != 2) & (st["timestamp"] / 1e6 > t_on)] / 1e6
    early_disarm = len(disarm) > 0 and disarm[0] < land_t
    row["absturz"] = bool(float(alt[selp].min()) < 0.5 or early_disarm or row["kill"])
    last = (ta >= win[1] - 5) & (ta <= win[1])
    lastp = (tp >= win[1] - 5) & (tp <= win[1])
    lastr = (tr >= win[1] - 5) & (tr <= win[1])
    row["erholt"] = bool(not row["absturz"] and last.any()
                         and np.percentile(tilt[last], 95) < 15
                         and np.abs(alt[lastp] - alt0).max() < 1.0
                         and np.abs(yaw[lastr]).max() < 30)
    return row


def fmt(v, spec=".1f") -> str:
    if isinstance(v, bool):
        return "ja" if v else "nein"
    if isinstance(v, float):
        return "-" if math.isnan(v) else format(v, spec)
    return str(v)


def main() -> int:
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument("batch", type=Path)
    p.add_argument("--md", type=Path)
    args = p.parse_args()
    rows = [evaluate(d) for d in sorted(args.batch.iterdir()) if (d / "run.json").exists()]
    cols = ["lauf", "gesperrt", "dauer", "ausloeser", "ab_s", "tilt", "gier", "hoehe", "absturz", "erholt"]
    lines = ["| " + " | ".join(cols) + " |", "|" + "---|" * len(cols)]
    for r in rows:
        if "fehler" in r:
            lines.append(f"| {r['lauf']} | {r['fehler']} |" + " |" * (len(cols) - 2))
            continue
        lines.append("| " + " | ".join(fmt(r[c]) for c in cols) + " |")
    text = "\n".join(lines)
    print(text)
    if args.md:
        args.md.write_text(text + "\n", encoding="utf-8")
    (args.batch / "auswertung.json").write_text(json.dumps(rows, indent=2, default=str))
    return 0


if __name__ == "__main__":
    sys.exit(main())
