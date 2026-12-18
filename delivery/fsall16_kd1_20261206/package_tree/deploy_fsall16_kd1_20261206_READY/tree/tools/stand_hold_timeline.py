#!/usr/bin/env python3
"""Join a -Debug field session into one per-tick stand/hold timeline.

Purpose (task: "log every published kp/kd/q target and the motor's actual
output torque"): the AS2-W field session already records two independent
streams per session directory:

  * debug_lowcmd.csv  - every published LowCmd frame (~500 Hz publish loop):
                        lowstate_tick, FSM state, mode_machine and, per
                        contract axis, slot/mode/q/dq/kp/kd/tau.
                        q/dq are the COMMANDED targets, tau is the feedforward
                        term (0 for every stand state).
  * low_capture_fast.log - LowState sampled every CAPTURE_MS (2 ms in -Debug):
                        per DDS slot q/dq/ddq/tau_est/mode/temp.

The two are aligned by the LowCmd row's lowstate_tick (the tick of the frame
the command was computed from). This script writes, into a per-run folder of
the project's CSV drop directory (`04_调试记录/csv/<log-id>/` when the session
lives under `04_调试记录/logs/field_sessions/`, log-id = session dir name; else
the session dir or --out):

  <session>_stand_hold_timeline.csv   one row per published frame, contract
                                      axis order, with kp/kd/q_target/
                                      dq_target/tau_ff and the aligned
                                      q_actual/dq_actual/tau_est
                                      (tau_est = driver-estimated joint
                                      torque; the only "actual torque" the
                                      robot exposes)
  <session>_stand_hold_axes.csv       per-axis steady-window table
                                      (kp/kd/q_target/q_actual/err/tau_est/
                                      tau_pd/|dq|max) for spreadsheets
  <session>_stand_hold_summary.txt    state segments, window note and the
                                      PD-vs-tau_est check
                                      tau_pd = kp*(q_target-q) + kd*(dq_target-dq)

No DDS, no publisher, no robot interaction: pure offline analysis of files
that were already archived.

Usage:
  python stand_hold_timeline.py <session_dir> [--out <dir>] [--state FixedStand]
                                [--window-start 40.0 --window-end 60.0]

Defaults: --state FixedStand, window = middle 5 s of the selected state run
(or the whole run when it is shorter than 5 s).
"""

from __future__ import annotations

import argparse
import bisect
import csv
import sys
from dataclasses import dataclass, field
from pathlib import Path

MOTOR_COUNT = 16
# FSM enum order in deploy/robots/as2w/common/as2w_publish.cpp (State). The
# getup1199/RISE63-only states are appended after EmergencyDamping, so the
# first nine indices are stable for every build.
STATE_NAMES = {
    0: "Passive",
    1: "FixStand",
    2: "FixedStand",
    3: "PolicyHandoff",
    4: "PolicyWalk",
    5: "Brake",
    6: "ReturnStand",
    7: "FixSquat",
    8: "EmergencyDamping",
    9: "BuildSpecific9",
    10: "BuildSpecific10",
    11: "BuildSpecific11",
}


@dataclass
class CmdRow:
    mono_ns: int
    tick: int
    state: int
    mode_machine: int
    slot: list = field(default_factory=list)
    mode: list = field(default_factory=list)
    q: list = field(default_factory=list)
    dq: list = field(default_factory=list)
    kp: list = field(default_factory=list)
    kd: list = field(default_factory=list)
    tau: list = field(default_factory=list)


def read_lowcmd(path: Path) -> list[CmdRow]:
    rows: list[CmdRow] = []
    with path.open("r", encoding="utf-8", errors="replace", newline="") as fh:
        for line in fh:
            if not line.startswith("DEBUG_LOWCMD,"):
                continue
            parts = line.rstrip("\n").split(",")
            # DEBUG_LOWCMD,mono_ns,tick,state,mode_machine + 16*7
            need = 5 + MOTOR_COUNT * 7
            if len(parts) < need:
                continue
            row = CmdRow(
                mono_ns=int(parts[1]),
                tick=int(parts[2]),
                state=int(parts[3]),
                mode_machine=int(parts[4]),
            )
            base = 5
            for i in range(MOTOR_COUNT):
                o = base + i * 7
                row.slot.append(int(parts[o]))
                row.mode.append(int(parts[o + 1]))
                row.q.append(float(parts[o + 2]))
                row.dq.append(float(parts[o + 3]))
                row.kp.append(float(parts[o + 4]))
                row.kd.append(float(parts[o + 5]))
                row.tau.append(float(parts[o + 6]))
            rows.append(row)
    return rows


def read_lowstate(path: Path):
    """Return (ticks sorted, dict tick -> (q[], dq[], tau[])) per DDS slot."""
    samples: dict[int, tuple[list, list, list]] = {}
    with path.open("r", encoding="utf-8", errors="replace", newline="") as fh:
        for line in fh:
            if not line.startswith("LOW_SAMPLE,"):
                continue
            parts = line.rstrip("\n").split(",")
            if len(parts) < 14 + MOTOR_COUNT * 6:
                continue
            tick = int(parts[4])
            q: list = []
            dq: list = []
            tau: list = []
            for i in range(MOTOR_COUNT):
                o = 14 + i * 6
                q.append(float(parts[o]))
                dq.append(float(parts[o + 1]))
                tau.append(float(parts[o + 3]))
            samples[tick] = (q, dq, tau)
    ticks = sorted(samples)
    return ticks, samples


def nearest(ticks: list[int], samples: dict, tick: int, tolerance: int = 20):
    if not ticks:
        return None
    pos = bisect.bisect_left(ticks, tick)
    best = None
    for cand in (pos - 1, pos):
        if 0 <= cand < len(ticks):
            t = ticks[cand]
            if best is None or abs(t - tick) < abs(best - tick):
                best = t
    if best is None or abs(best - tick) > tolerance:
        return None
    return best, samples[best]


def segments(rows: list[CmdRow]):
    """Yield (state, first_index, last_index) runs of constant state."""
    if not rows:
        return
    start = 0
    for i in range(1, len(rows)):
        if rows[i].state != rows[start].state:
            yield rows[start].state, start, i - 1
            start = i
    yield rows[start].state, start, len(rows) - 1


def median(values):
    s = sorted(values)
    n = len(s)
    if n == 0:
        return float("nan")
    return s[n // 2] if n % 2 else 0.5 * (s[n // 2 - 1] + s[n // 2])


def main() -> int:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("session_dir", type=Path)
    ap.add_argument("--out", type=Path, default=None)
    ap.add_argument("--state", default="FixedStand")
    ap.add_argument("--window-start", type=float, default=None, help="seconds into the selected state")
    ap.add_argument("--window-end", type=float, default=None)
    args = ap.parse_args()

    session = args.session_dir
    cmd_path = session / "debug_lowcmd.csv"
    low_path = session / "low_capture_fast.log"
    for p in (cmd_path, low_path):
        if not p.is_file():
            print(f"FATAL: missing {p}", file=sys.stderr)
            return 2

    rows = read_lowcmd(cmd_path)
    if not rows:
        print("FATAL: no DEBUG_LOWCMD rows", file=sys.stderr)
        return 2
    ticks, samples = read_lowstate(low_path)
    if not ticks:
        print("FATAL: no LOW_SAMPLE rows", file=sys.stderr)
        return 2

    # Contract axis order == debug_lowcmd column order; the slot column maps
    # each contract axis to its DDS slot in the LowState sample.
    slot_of_contract = rows[0].slot

    joined = []  # (cmd_row, q_act[], dq_act[], tau_est[]) or q_act None
    matched = 0
    for row in rows:
        hit = nearest(ticks, samples, row.tick)
        if hit is None:
            joined.append((row, None, None, None))
            continue
        _, (q_all, dq_all, tau_all) = hit
        q = [q_all[s] for s in slot_of_contract]
        dq = [dq_all[s] for s in slot_of_contract]
        tau = [tau_all[s] for s in slot_of_contract]
        joined.append((row, q, dq, tau))
        matched += 1

    # Default output: the project CSV drop directory next to logs/
    # (<04_调试记录>/csv for a session under <04_调试记录>/logs/field_sessions/).
    if args.out is not None:
        out = args.out
    elif session.parent.name == "field_sessions" and session.parent.parent.parent.name == "04_调试记录":
        # One folder per run: 04_调试记录/csv/<log-id>/ (log-id = session dir name).
        out = session.parent.parent.parent / "csv" / session.name
    else:
        out = session
    out.mkdir(parents=True, exist_ok=True)
    prefix = session.name

    timeline = out / f"{prefix}_stand_hold_timeline.csv"
    with timeline.open("w", encoding="utf-8", newline="") as fh:
        w = csv.writer(fh)
        header = ["mono_ns", "lowstate_tick", "state", "state_name", "mode_machine"]
        for i in range(MOTOR_COUNT):
            header += [f"a{i}_slot", f"a{i}_kp", f"a{i}_kd",
                       f"a{i}_q_target", f"a{i}_dq_target", f"a{i}_tau_ff",
                       f"a{i}_q_actual", f"a{i}_dq_actual", f"a{i}_tau_est"]
        w.writerow(header)
        for row, q, dq, tau in joined:
            out_row = [row.mono_ns, row.tick, row.state,
                       STATE_NAMES.get(row.state, str(row.state)), row.mode_machine]
            for i in range(MOTOR_COUNT):
                out_row += [row.slot[i], row.kp[i], row.kd[i], row.q[i],
                            row.dq[i], row.tau[i]]
                if q is None:
                    out_row += ["", "", ""]
                else:
                    out_row += [q[i], dq[i], tau[i]]
            w.writerow(out_row)

    # ── summary ────────────────────────────────────────────────────────────
    t0 = rows[0].mono_ns
    lines = []
    lines.append(f"session: {session}")
    lines.append(f"lowcmd rows: {len(rows)}  lowstate samples: {len(ticks)}  "
                 f"tick-joined: {matched} ({100.0 * matched / len(rows):.1f}%)")
    lines.append(f"timeline: {timeline}")
    lines.append("")
    lines.append("state segments (published frames, mono seconds from first frame):")
    for state, a, b in segments(rows):
        dur = (rows[b].mono_ns - rows[a].mono_ns) / 1e9
        lines.append(f"  {STATE_NAMES.get(state, state):>16}  frames={b - a + 1:6d}  "
                     f"t=[{(rows[a].mono_ns - t0) / 1e9:8.3f}, {(rows[b].mono_ns - t0) / 1e9:8.3f}]s  "
                     f"dur={dur:7.3f}s")

    # select the requested state run (longest one)
    runs = [(s, a, b) for s, a, b in segments(rows) if STATE_NAMES.get(s, "") == args.state]
    if not runs:
        lines.append("")
        lines.append(f"NOTE: state {args.state!r} not present; no per-axis window written.")
    else:
        _, a, b = max(runs, key=lambda r: r[2] - r[1])
        run_seconds = (rows[b].mono_ns - rows[a].mono_ns) / 1e9
        ws = args.window_start if args.window_start is not None else max(0.0, run_seconds / 2 - 2.5)
        we = args.window_end if args.window_end is not None else min(run_seconds, ws + 5.0)
        sel = []
        for idx in range(a, b + 1):
            t = (rows[idx].mono_ns - rows[a].mono_ns) / 1e9
            if ws <= t <= we:
                sel.append(joined[idx])
        lines.append("")
        lines.append(f"{args.state} window [{ws:.2f}, {we:.2f}]s of the run "
                     f"(run length {run_seconds:.2f}s), frames={len(sel)}")
        lines.append("NOTE: q_target/dq_target/kp/kd are the published LowCmd values for the")
        lines.append("      contract axis' DDS slot; q_actual/dq_actual/tau_est are that slot's")
        lines.append("      raw LowState values, i.e. JOINT-SIDE signs (the policy/place-holder")
        lines.append("      model signs are NOT applied here). err = q_target - q_actual.")
        lines.append("axis  slot  kp    kd    q_target  q_actual  err(qt-qa)  tau_est  tau_pd  |dq|max")
        axis_rows = []
        for i in range(MOTOR_COUNT):
            kp = median(r.kp[i] for r, *_ in sel)
            kd = median(r.kd[i] for r, *_ in sel)
            qt = median(r.q[i] for r, *_ in sel)
            slot = rows[0].slot[i]
            qa = [q[i] for _, q, _, _ in sel if q is not None]
            ta = [t[i] for _, _, _, t in sel if t is not None]
            dq = [d[i] for _, _, d, _ in sel if d is not None]
            if not qa:
                continue
            qam = median(qa)
            tam = median(ta)
            pd = median(r.kp[i] * (r.q[i] - q[i]) + r.kd[i] * (r.dq[i] - d[i])
                        for r, q, d, _ in sel if q is not None)
            dqm = max(abs(v) for v in dq) if dq else float("nan")
            axis_rows.append([i, slot, f"{kp:.4f}", f"{kd:.4f}", f"{qt:.6f}",
                              f"{qam:.6f}", f"{qt - qam:.6f}", f"{tam:.3f}",
                              f"{pd:.3f}", f"{dqm:.4f}"])
            lines.append(f"a{i:<2}  {slot:4d}  {kp:5.1f} {kd:4.2f} {qt:9.5f} {qam:9.5f} "
                         f"{qt - qam:10.5f}  {tam:7.2f}  {pd:6.2f}  {dqm:6.3f}")

    summary = out / f"{prefix}_stand_hold_summary.txt"
    text = "\n".join(lines) + "\n"
    summary.write_text(text, encoding="utf-8")
    print(text, end="")
    print(f"written: {timeline}")
    print(f"written: {summary}")

    # Machine-readable per-axis table for the same window (spreadsheet friendly).
    if runs:
        table = out / f"{prefix}_stand_hold_axes.csv"
        with table.open("w", encoding="utf-8", newline="") as fh:
            w = csv.writer(fh)
            w.writerow(["axis", "slot", "kp", "kd", "q_target", "q_actual",
                        "err", "tau_est", "tau_pd", "dq_abs_max"])
            w.writerows(axis_rows)
        print(f"written: {table}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
