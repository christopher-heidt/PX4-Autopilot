#!/usr/bin/env python3
"""Gazebo test of the safety concept: are faults beyond their limits cleared reliably?

Motor limits from the report "Stabilitaetsgrenzen der Motor-Faults (PX4-Hooks)" (SciDom SITL,
14./15.12.2026), now the parameters FI_MST_*; gyro limit FI_GYR_BIAS_MAX (v4 series);
battery: the safety concept reacts to the PX4 battery warning.

Limits from the report "Stabilitaetsgrenzen der Motor-Faults (PX4-Hooks)" (SciDom SITL,
14./15.12.2026), now the parameters FI_MST_* (fault_injection_motor_limits_params.c).

Every case flies with a fresh simulation (SciDom, headless), only through the PX4 shell:
  takeoff to --hoehe (default 10 m; the report used 5 m) and Hold -> settle
  -> fault_injection motor <type> <motor> <value> -d 10 -> 20 s recovery -> land
The safety concept runs with the flight test values of params/sicherheitskonzept.params
(without the multi-IMU settings: the Gazebo model has one IMU, and without RC settings).

Groups (motor: one motor = worst motor of the report, and all motors):
  ueber    value clearly beyond the limit: the safety concept should clear it, vehicle recovers
  grenze   value exactly at the limit: the fault should run its 10 s unchanged
  kombi    several faults at once, each within its margin value
  abstand  proposed flight values with safety margin (MARGIN): no reaction expected
  gyro     gyro bias at the limit 0.025 (no reaction) and beyond 0.08 x / 0.2 z (cleared;
           FI_GYR_BIAS_MAX raised for the test)
  batterie leak 2 Ohm with BAT_LOW_THR raised so the warning comes during the flight
  extrem   far beyond the limits (motor off, 0.25 s dead time, 1 s delay, 1 rad/s gyro bias,
           0.2 Ohm leak): the safety concept must clear them at once
  sperre   FI_MST_EN = 1 and FI_GYR_BIAS_MAX 0.025: commands beyond the limits are rejected

Afterwards: python3 auswertung_sicherheitskonzept.py <batch folder>

Run with the ORCAS workspace sourced and NO simulation running.
"""

from __future__ import annotations

import argparse
import json
import os
import re
import shutil
import signal
import subprocess
import sys
import time
from datetime import datetime
from pathlib import Path

SCRIPT_DIR = Path(__file__).resolve().parent
PARAM_FILE = SCRIPT_DIR.parent.parent / "src" / "modules" / "fault_injection" / "params" / "sicherheitskonzept.params"
DEFAULT_ROOT = Path.home() / "orcas-ws" / "experiments" / "sicherheitskonzept_gazebo"
LEFTOVER_PATTERNS = ["px4_sitl_default/bin/px4", "gz sim"]

# Parameters of sicherheitskonzept.params that do not fit the single-IMU Gazebo SITL without RC
SKIP_PARAMS = {"EKF2_MULTI_IMU", "SENS_IMU_MODE", "EKF2_SEL_IMU_RAT", "EKF2_SEL_IMU_ANG",
               "EKF2_SEL_ERR_RED", "NAV_RCL_ACT", "COM_RC_LOSS_T", "COM_RCL_EXCEPT", "COM_RC_OVERRIDE"}
EXTRA_PARAMS = [
    ("NAV_DLL_ACT", "0"),       # no ground station
    ("COM_RC_IN_MODE", "4"),    # no RC in the simulation
    ("FI_MOT_EFF_MIN", "0"),    # old shared floor 0.5 would reject LoE 0.425 and 0.3
    ("FI_MST_EN", "0"),         # beyond the limit: warn only (test phase)
]

# (group, CLI type, motor, value); motor "all" = all motors
LIMITS = {  # type: (worst single motor, single limit, all-motor limit, beyond single, beyond all)
    "rotor-speed-loss": (1, 0.712, 0.538, 0.6, 0.45),
    "loe": (2, 0.425, 0.613, 0.3, 0.4),
    "rotor-speed-limit": (3, 0.5, 0.5, 0.45, 0.45),
    "deadtime": (3, 0.145, 0.02, 0.2, 0.04),
    "delay": (0, 0.375, 0.125, 0.5, 0.25),
}

# Proposal for flight-test values with safety margin (about 10 % of the effectiveness range
# for loss/LoE/limit, 20 % for the time faults): the safety concept should NOT react here.
MARGIN = {
    "rotor-speed-loss": (1, 0.78, 0.6),
    "loe": (2, 0.5, 0.68),
    "rotor-speed-limit": (3, 0.55, 0.55),
    "deadtime": (3, 0.115, 0.016),
    "delay": (0, 0.3, 0.1),
}


def build_cases(groups: list[str], types: list[str]) -> list[dict]:
    """Each case: name, fault command (after 'fault_injection'), extra params, and
    optional commands sent before that must be rejected."""
    cases = []
    for group in groups:
        if group in ("ueber", "grenze"):
            for ftype in types:
                motor, lim1, lim_all, over1, over_all = LIMITS[ftype]
                vals = (lim1, lim_all) if group == "grenze" else (over1, over_all)
                for m, v in zip((str(motor), "all"), vals):
                    cases.append({"group": group, "name": f"{ftype}_{m}_{v:g}",
                                  "cli": ["motor", ftype, m, f"{v:g}", "-d", "10"]})
        elif group == "abstand":
            for ftype in types:
                motor, v1, v_all = MARGIN[ftype]
                for m, v in ((str(motor), v1), ("all", v_all)):
                    cases.append({"group": group, "name": f"{ftype}_{m}_{v:g}",
                                  "cli": ["motor", ftype, m, f"{v:g}", "-d", "10"]})
        elif group == "kombi":
            # several faults at once, each within its own (margin) limit
            cases.append({"group": group, "name": "loe1_0.5+loss2_0.78",
                          "cli_pre": [["motor", "loe", "1", "0.5", "-d", "10"]],
                          "cli": ["motor", "rotor-speed-loss", "2", "0.78", "-d", "10"]})
            cases.append({"group": group, "name": "gyro_0.025+loe2_0.5",
                          "cli_pre": [["imu", "gyro-bias", "0", "0.025", "0", "0", "-d", "10"]],
                          "cli": ["motor", "loe", "2", "0.5", "-d", "10"]})
            cases.append({"group": group, "name": "delay_all_0.1+deadtime_all_0.016",
                          "cli_pre": [["motor", "delay", "all", "0.1", "-d", "10"]],
                          "cli": ["motor", "deadtime", "all", "0.016", "-d", "10"]})
        elif group == "gyro":
            cases.append({"group": group, "name": "x_0.025",
                          "cli": ["imu", "gyro-bias", "0", "0.025", "0", "0", "-d", "10"]})
            for axis, v in (("x", 0.08), ("z", 0.2)):
                b = ["0", "0", "0"]
                b["xyz".index(axis)] = f"{v:g}"
                cases.append({"group": group, "name": f"{axis}_{v:g}",
                              "cli": ["imu", "gyro-bias", "0", *b, "-d", "10"],
                              "params": [("FI_GYR_BIAS_MAX", "0.2")]})
        elif group == "batterie":
            cases.append({"group": group, "name": "leak_2ohm",
                          "cli": ["battery", "leak", "2", "-d", "10"],
                          "params": [("BAT_LOW_THR", "0.955"), ("BAT_CRIT_THR", "0.07"),
                                     ("BAT_EMERGEN_THR", "0.05")]})
        elif group == "extrem":
            # far beyond every limit, up to the absolute parameter ranges
            for name, cli, params in (
                ("loss_1_0_motor_aus", ["motor", "rotor-speed-loss", "1", "0", "-d", "10"], []),
                ("loe_2_0_motor_aus", ["motor", "loe", "2", "0", "-d", "10"], []),
                ("loss_all_0.2", ["motor", "rotor-speed-loss", "all", "0.2", "-d", "10"], []),
                ("limit_all_0.2", ["motor", "rotor-speed-limit", "all", "0.2", "-d", "10"], []),
                ("deadtime_3_0.25", ["motor", "deadtime", "3", "0.25", "-d", "10"], []),
                ("deadtime_all_0.25", ["motor", "deadtime", "all", "0.25", "-d", "10"], []),
                ("delay_all_1.0", ["motor", "delay", "all", "1.0", "-d", "10"], [("FI_MOT_TAU_MAX", "1.0")]),
                ("gyro_x_1.0", ["imu", "gyro-bias", "0", "1.0", "0", "0", "-d", "10"], [("FI_GYR_BIAS_MAX", "1.0")]),
                ("gyro_z_1.0", ["imu", "gyro-bias", "0", "0", "0", "1.0", "-d", "10"], [("FI_GYR_BIAS_MAX", "1.0")]),
                ("batterie_leak_0.2ohm", ["battery", "leak", "0.2", "-d", "10"], [("FI_BAT_RLK_MIN", "0.1")]),
            ):
                cases.append({"group": group, "name": name, "cli": cli, "params": params})
        elif group == "sperre":
            cases.append({"group": group, "name": "abgelehnt_dann_grenze",
                          "reject": [["motor", "rotor-speed-loss", "all", "0.45", "-d", "10"],
                                     ["motor", "loe", "2", "0.3", "-d", "10"],
                                     ["motor", "delay", "0", "0.5", "-d", "10"],
                                     ["imu", "gyro-bias", "0", "0.05", "0", "0", "-d", "10"]],
                          "cli": ["motor", "loe", "2", "0.425", "-d", "10"],
                          "params": [("FI_MST_EN", "1"), ("FI_MOT_EFF_MIN", "0.4")]})
            cases.append({"group": group, "name": "zweiter_motorfehler",
                          "cli_pre": [["motor", "loe", "2", "0.5", "-d", "10"]],
                          "reject": [["motor", "delay", "all", "0.1", "-d", "10"],
                                     ["motor", "rotor-speed-loss", "1", "0.78", "-d", "10"],
                                     ["motor", "loe", "1", "0.5", "-d", "10"]],
                          "params": [("FI_MST_EN", "1"), ("FI_MOT_EFF_MIN", "0.4")]})
    return cases


# --------------------------------------------------------------------------- processes


def running(pattern: str) -> list[int]:
    result = subprocess.run(["pgrep", "-f", pattern], capture_output=True, text=True)
    return [int(p) for p in result.stdout.split() if int(p) != os.getpid()]


def start_group(cmd: list[str], log_path: Path) -> subprocess.Popen:
    log = open(log_path, "w", encoding="utf-8")
    return subprocess.Popen(cmd, stdout=log, stderr=subprocess.STDOUT, stdin=subprocess.PIPE,
                            start_new_session=True)


def stop_group(proc: subprocess.Popen | None) -> None:
    if proc is None or proc.poll() is not None:
        return
    for sig in (signal.SIGINT, signal.SIGTERM, signal.SIGKILL):
        try:
            os.killpg(proc.pid, sig)
        except ProcessLookupError:
            return
        try:
            proc.wait(timeout=30 if sig == signal.SIGINT else 10)
            return
        except subprocess.TimeoutExpired:
            pass


def wait_for_clean_system(timeout_s: float = 30.0) -> None:
    deadline = time.monotonic() + timeout_s
    while time.monotonic() < deadline:
        if not any(running(p) for p in LEFTOVER_PATTERNS):
            return
        time.sleep(1.0)
    for pattern in LEFTOVER_PATTERNS:
        for pid in running(pattern):
            try:
                os.kill(pid, signal.SIGKILL)
            except ProcessLookupError:
                pass
    time.sleep(2.0)


class Px4:
    def __init__(self) -> None:
        build = Path(os.environ["PX4_AUTOPILOT_DIR"]) / "build" / "px4_sitl_default"
        self.bin = build / "bin"
        self.log_dir = build / "rootfs" / "0" / "log"

    def run(self, module: str, *args: str, timeout: float = 10) -> str:
        cmd = [str(self.bin / f"px4-{module}"), "--instance", "0", *args]
        try:
            r = subprocess.run(cmd, capture_output=True, text=True, timeout=timeout)
        except subprocess.TimeoutExpired:
            return ""
        return (r.stdout + r.stderr).strip()

    def field(self, topic: str, name: str) -> float | None:
        out = self.run("listener", topic, "-n", "1")
        m = re.search(rf"^\s*{name}:\s*(-?[\d.eE+-]+|nan)", out, re.M)
        return float(m.group(1)) if m else None

    def armed(self) -> bool | None:
        v = self.field("vehicle_status", "arming_state")
        return None if v is None else v == 2

    def alt(self) -> float | None:
        z = self.field("vehicle_local_position", "z")
        return None if z is None else -z


def log(f, text: str) -> None:
    line = f"[{datetime.now():%H:%M:%S}] {text}"
    print(line, flush=True)
    f.write(line + "\n")
    f.flush()


def fly_case(px4: Px4, run_dir: Path, case: dict, args) -> dict:
    info: dict = {"events": []}
    with open(run_dir / "test.log", "w", encoding="utf-8") as f:
        def ev(name: str, **data) -> None:
            info["events"].append({"event": name, "wall_time": time.time(), **data})
            log(f, f"{name} {data if data else ''}")

        deadline = time.monotonic() + 120
        while px4.armed() is None:
            if time.monotonic() > deadline:
                raise RuntimeError("PX4 did not come up within 120 s")
            time.sleep(2)
        ev("px4_up")

        params = []
        for line in PARAM_FILE.read_text(encoding="utf-8").splitlines():
            parts = line.split("\t")
            if line.startswith("#") or len(parts) < 4 or parts[2] in SKIP_PARAMS:
                continue
            params.append((parts[2], parts[3]))
        params += EXTRA_PARAMS + [("MIS_TAKEOFF_ALT", f"{args.hoehe:g}"),
                                  ("THR_MDL_FAC", f"{args.thr_mdl_fac:g}"),
                                  ("FI_SAF_RATE_ERR", f"{args.rate_err:g}")] + case.get("params", []) \
            + [tuple(kv.split("=", 1)) for kv in args.param]
        for name, value_s in params:
            px4.run("param", "set", name, value_s)
        set_names = [n for n, _ in params]
        px4.run("fault_injection", "start")
        ev("params_set")

        deadline = time.monotonic() + 90
        while not px4.armed():
            if time.monotonic() > deadline:
                raise RuntimeError("takeoff not possible within 90 s")
            px4.run("commander", "takeoff")
            time.sleep(4)
        ev("armed_takeoff")
        deadline = time.monotonic() + 60
        while (px4.alt() or 0.0) < args.hoehe - 0.3:
            if time.monotonic() > deadline:
                raise RuntimeError("hover height not reached")
            time.sleep(0.5)
        ev("hover_reached", alt=px4.alt())
        time.sleep(args.settle)

        for pre in case.get("cli_pre", []):
            out = px4.run("fault_injection", *pre)
            ev("fault_on_pre", cmd="fault_injection " + " ".join(pre), response=out.splitlines()[-1:])
        info["rejected"] = []
        for rej in case.get("reject", []):
            out = px4.run("fault_injection", *rej)
            ok = "rejected" in out
            info["rejected"].append({"cmd": " ".join(rej), "rejected": ok, "response": out.splitlines()[-1:]})
            ev("reject_check", cmd=" ".join(rej), rejected=ok)
        cli = case.get("cli", [])
        out = px4.run("fault_injection", *cli) if cli else "no main command"
        ev("fault_on", cmd="fault_injection " + " ".join(cli), response=out.splitlines()[-3:])

        t_end = time.monotonic() + 30
        min_alt = 1e9
        while time.monotonic() < t_end:
            a = px4.alt()
            if a is not None:
                min_alt = min(min_alt, a)
            if px4.armed() is False:
                ev("disarmed_in_flight")
                break
            time.sleep(0.5)
        info["min_alt_polled"] = min_alt
        info["status_after"] = px4.run("fault_injection", "status")
        ev("status", text=info["status_after"].splitlines()[-12:])

        if px4.armed():
            px4.run("commander", "land")
            ev("land_requested")
            deadline = time.monotonic() + 60
            while px4.armed() and time.monotonic() < deadline:
                time.sleep(1)
            ev("landed" if not px4.armed() else "land_timeout")

        # The SITL keeps parameters between starts: back to the firmware defaults, so a
        # normal simulation afterwards does not inherit the test settings.
        px4.run("param", "reset", *set_names)
        ev("params_reset")
    return info


def copy_latest_ulog(log_dir: Path, since: float, target: Path) -> str | None:
    deadline = time.time() + 20
    while time.time() < deadline:
        cands = [p for p in log_dir.glob("*/*.ulg") if p.stat().st_mtime >= since]
        if cands:
            newest = max(cands, key=lambda p: p.stat().st_mtime)
            size = newest.stat().st_size
            time.sleep(2)
            if newest.stat().st_size == size:
                shutil.copy2(newest, target)
                return str(newest)
        time.sleep(1)
    return None


def main() -> int:
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument("--gruppen", nargs="+", choices=["ueber", "grenze", "abstand", "kombi", "gyro", "batterie", "sperre", "extrem"],
                   default=["ueber", "grenze", "gyro", "batterie", "sperre"])
    p.add_argument("--faelle", nargs="+", default=[], metavar="TEXT",
                   help="only cases whose name contains one of these texts")
    p.add_argument("--param", action="append", default=[], metavar="NAME=WERT",
                   help="extra parameter for every run (last wins), e.g. FI_ABT_TILT=0")
    p.add_argument("--typen", nargs="+", choices=list(LIMITS), default=list(LIMITS))
    p.add_argument("--sim-config", default="adp_anomaly_integration::scidom")
    p.add_argument("--gui", action="store_true", help="Gazebo with GUI (default headless)")
    p.add_argument("--wdh", type=int, default=1, help="fly every case this many times")
    p.add_argument("--thr-mdl-fac", type=float, default=0.67,
                   help="THR_MDL_FAC (report 0.67; 0 = Gazebo model without hover oscillation)")
    p.add_argument("--rate-err", type=float, default=120.0,
                   help="FI_SAF_RATE_ERR [deg/s] (flight value 60; 120 with THR_MDL_FAC 0.67)")
    p.add_argument("--hoehe", type=float, default=10.0, help="hover height [m] (report: 5 m)")
    p.add_argument("--settle", type=float, default=10.0, help="hover before the fault [s]")
    p.add_argument("--out-root", type=Path, default=DEFAULT_ROOT)
    p.add_argument("--dry-run", action="store_true")
    args = p.parse_args()

    cases = [c for c in build_cases(args.gruppen, args.typen)
             if not args.faelle or any(f in c["name"] for f in args.faelle) for _ in range(args.wdh)]
    print(f"{len(cases)} Laeufe (~{3 * len(cases)} min):")
    for i, c in enumerate(cases, 1):
        print(f"  {i:2d}  {c['group']:8s} fault_injection {' '.join(c.get('cli') or c['cli_pre'][0])}")
    if args.dry_run:
        return 0
    if not os.environ.get("PX4_AUTOPILOT_DIR"):
        print("PX4_AUTOPILOT_DIR is not set. Run `source ~/orcas-ws/setup.bash` first.")
        return 2
    if any(running(pat) for pat in LEFTOVER_PATTERNS):
        print("A simulation is already running. Close it first.")
        return 2

    px4 = Px4()
    batch = args.out_root / f"motor_{datetime.now():%Y%m%d_%H%M%S}"
    batch.mkdir(parents=True)
    print(f"Ergebnisse: {batch}")
    summary = []
    for i, case in enumerate(cases, 1):
        name = f"{i:02d}_{case['group']}_{case['name']}"
        run_dir = batch / name
        run_dir.mkdir()
        print(f"\n=== Lauf {i}/{len(cases)}: {name} ===", flush=True)
        sim_cmd = ["orcas", "sim", "px4", args.sim_config] + ([] if args.gui else ["--headless"])
        start = time.time()
        sim = start_group(sim_cmd, run_dir / "simulation.log")
        info = {"group": case["group"], "case": case, "ok": False}
        try:
            info.update(fly_case(px4, run_dir, case, args))
            info["ok"] = True
        except Exception as exc:  # noqa: BLE001
            print(f"ERROR: {exc}")
            info["error"] = str(exc)
        finally:
            stop_group(sim)
            wait_for_clean_system()
            info["ulog_source"] = copy_latest_ulog(px4.log_dir, start, run_dir / "flight.ulg")
            (run_dir / "run.json").write_text(json.dumps(info, indent=2), encoding="utf-8")
        summary.append((name, info["ok"]))
    print("\nZusammenfassung:")
    for name, ok in summary:
        print(f"  {name:45s} {'ok' if ok else 'FEHLER'}")
    print(f"Ergebnisse: {batch}")
    return 0


if __name__ == "__main__":
    sys.exit(main())
