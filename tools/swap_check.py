"""Pass/fail of battery swap runs: each summary.json against models/swap_checks.toml, and the runs' hashes against each other."""

import argparse
import json
import sys
import tomllib
from pathlib import Path

CHECKS = Path(__file__).resolve().parent.parent / "models" / "swap_checks.toml"
STEPS = ("pick_drone", "carry_to_swap", "remove_battery", "place_depleted", "take_charged", "insert_battery",
         "move_to_pad", "takeoff")
AT_MOST = ("peak_button_force_n", "peak_drone_contact_n", "arm_contacts", "drone_drops", "max_tracking_error_mm",
           "max_following_error_mrad")


def steps_in_order(summary) -> tuple[bool, str]:
    """All eight steps, in order, each ending within its timeout."""
    steps = summary.get("steps", [])
    if summary.get("outcome") != "done" or tuple(s["name"] for s in steps) != STEPS:
        return False, f"{summary.get('outcome')}: {summary.get('stop_reason') or 'steps missing'}"
    last = 0.0
    for s in steps:
        if s["end_s"] is None or s["start_s"] < last or s["end_s"] - s["start_s"] > s["timeout_s"]:
            return False, f"{s['name']} out of order or over its {s['timeout_s']} s"
        last = s["end_s"]
    return True, f"{len(steps)} steps in {last:.1f} s"


def evaluate(summary, checks) -> list[dict]:
    """One row per check of one run: name, value, limit, unit, ok and reason."""
    m = summary.get("metrics", {})

    def row(name, value, ok, limit=None):
        spec = checks[name]
        return {"name": name, "value": value, "limit": spec.get("limit", limit), "unit": spec.get("unit", ""),
                "ok": bool(ok), "reason": spec["reason"]}

    ok, detail = steps_in_order(summary)
    rows = [row("steps_in_order", detail, ok)]
    battery = m.get("battery_in_drone")
    rows.append(row("charged_battery_latched", f"{battery}, latched {m.get('battery_in_drone_latched')}",
                    battery == "battery_2" and m.get("battery_in_drone_latched") is True))
    slot = m.get("depleted_slot_error_mm")
    rows.append(row("depleted_in_rack", slot, slot is not None and slot <= checks["depleted_in_rack"]["limit"]
                    and m.get("depleted_in_rack") is True))
    for name in AT_MOST:
        value = m.get(name)
        rows.append(row(name, value, value is not None and value <= checks[name]["limit"]))
    gap = m.get("release_gap_mm")
    rows.append(row("release_gap_mm", gap, gap is not None and abs(gap) <= checks["release_gap_mm"]["limit"]))
    lift = m.get("lift_m")
    rows.append(row("lift_m", lift, lift is not None and lift >= checks["lift_m"]["limit"]))
    return rows


def deterministic(summaries, checks) -> dict:
    """Every run's log hash equal (needs two runs of the same seed)."""
    hashes = [s.get("hash") for s in summaries]
    ok = len(hashes) >= 2 and len(set(hashes)) == 1 and len({s.get("seed") for s in summaries}) == 1
    return {"name": "deterministic", "value": " ".join(map(str, hashes)), "limit": None, "unit": "",
            "ok": ok, "reason": checks["deterministic"]["reason"]}


def check(summaries, checks) -> list[dict]:
    """Rows of the first run's checks, any check failed by a later run marked failed, then the hash check."""
    rows = evaluate(summaries[0], checks)
    for other in summaries[1:]:
        for r, o in zip(rows, evaluate(other, checks)):
            r["ok"] = r["ok"] and o["ok"]
    return rows + [deterministic(summaries, checks)]


def table(rows) -> str:
    def show(v):
        return f"{v:g}" if isinstance(v, (int, float)) and not isinstance(v, bool) else str(v)

    lines = [f"{'check':26} {'value':>34} {'limit':>11}  result"]
    for r in rows:
        limit = "" if r["limit"] is None else f"{show(r['limit'])} {r['unit']}".strip()
        lines.append(f"{r['name']:26} {show(r['value']):>34} {limit:>11}  {'pass' if r['ok'] else 'FAIL'}")
    return "\n".join(lines)


def main(argv=None) -> int:
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("summaries", nargs="+", type=Path, help="summary.json of each run (two of one seed for the hash)")
    ap.add_argument("--checks", type=Path, default=CHECKS)
    ap.add_argument("--json", type=Path, help="also write the rows here")
    args = ap.parse_args(argv)
    checks = tomllib.loads(args.checks.read_text(encoding="utf-8"))
    rows = check([json.loads(p.read_text(encoding="utf-8")) for p in args.summaries], checks)
    print(table(rows))
    if args.json:
        args.json.write_text(json.dumps(rows, indent=1) + "\n", encoding="utf-8", newline="\n")
    passed = all(r["ok"] for r in rows)
    print("all checks pass" if passed else "some checks FAIL")
    return 0 if passed else 1


if __name__ == "__main__":
    sys.exit(main())
