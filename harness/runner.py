"""CLI & Reporting Runner for the Universal Digital Twin Harness."""

import argparse
import json
import sys
from pathlib import Path
from typing import Any, Dict, List

from .presets import MACHINE_PRESETS, get_preset
from .importers import validate_twin_schema
from .validators import run_full_harness, format_markdown_report


def main() -> int:
    parser = argparse.ArgumentParser(description="Universal Digital Twin Harness CLI Runner")
    parser.add_argument("--preset", help="Evaluate a single built-in preset by key")
    parser.add_argument("--all", action="store_true", help="Evaluate all built-in presets")
    parser.add_argument("--file", help="Path to a Digital Twin JSON specification file")
    parser.add_argument("--payload", type=float, default=2.5, help="Simulated payload in kg")
    parser.add_argument("--format", choices=("text", "json", "markdown"), default="text")
    args = parser.parse_args()

    targets: List[Dict[str, Any]] = []
    if args.file:
        data = json.loads(Path(args.file).read_text(encoding="utf-8"))
        ok, errs = validate_twin_schema(data)
        if not ok:
            print("Schema errors:", "; ".join(errs), file=sys.stderr)
            return 2
        targets.append(data)
    elif args.preset:
        twin = get_preset(args.preset)
        if not twin:
            print(f"Unknown preset '{args.preset}'. Available: {', '.join(MACHINE_PRESETS)}", file=sys.stderr)
            return 2
        targets.append(twin)
    else:
        for key in MACHINE_PRESETS:
            preset_twin = get_preset(key)
            if preset_twin is not None:
                targets.append(preset_twin)

    reports = [run_full_harness(t, payload_kg=args.payload) for t in targets]

    if args.format == "json":
        print(json.dumps(reports, indent=2))
    elif args.format == "markdown":
        print(format_markdown_report(reports))
    else:
        for r in reports:
            s = r["summary"]
            print(
                f"[{r['overall_status']}] {r['machine_name']} | "
                f"Checks: {s['passed']}/{s['checks_total']} PASS, {s['warned']} WARN, {s['failed']} FAIL | "
                f"Peak Torque: {s['peak_torque_pct']}% | Probes: {s['fault_probes_passed']}"
            )

    return 1 if any(r["overall_status"] == "FAIL" for r in reports) else 0


if __name__ == "__main__":
    raise SystemExit(main())
