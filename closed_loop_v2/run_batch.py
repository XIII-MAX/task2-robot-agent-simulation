import argparse
import csv
import json
from pathlib import Path

from closed_loop_v2.run_closed_loop import run_trial
from closed_loop_v2.verify_closed_loop import verify_run
from closed_loop_v2.common import write_json


if __name__ == "__main__":
    parser = argparse.ArgumentParser()
    parser.add_argument("--seeds", type=int, default=4)
    parser.add_argument("--seed-start", type=int, default=92010000)
    parser.add_argument("--scenarios", default="nominal,mixed")
    parser.add_argument("--output", required=True)
    args = parser.parse_args()
    root = Path(args.output)
    root.mkdir(parents=True, exist_ok=False)
    write_json(root/"metadata.json", {"seed_start": args.seed_start, "seeds": args.seeds,
               "scenarios": args.scenarios.split(","), "methods": ["world_model", "reactive"],
               "architecture": "11_independent_processes", "max_ticks": 400})
    rows = []
    for scenario in args.scenarios.split(","):
        for seed in range(args.seed_start, args.seed_start+args.seeds):
            for method in ("world_model", "reactive"):
                run_dir = root/f"{scenario}_{seed}_{method}"
                print(f"START {scenario} {seed} {method}", flush=True)
                summary = run_trial(seed, scenario, method, run_dir, max_ticks=400, sleep=0.001)
                verification = verify_run(run_dir)
                row = {k: v for k, v in summary.items() if k not in ("task_counts", "calibration_count",
                                                                     "calibrated_speed", "ports")}
                row["calibrations_ground"] = summary["calibration_count"]["ground"]
                row["calibrations_aerial"] = summary["calibration_count"]["aerial"]
                row["speed_ground"] = summary["calibrated_speed"]["ground"]
                row["speed_aerial"] = summary["calibrated_speed"]["aerial"]
                row["verification_passed"] = verification["passed"]
                rows.append(row)
                with (root/"runs.csv").open("w", newline="", encoding="utf-8") as f:
                    writer = csv.DictWriter(f, fieldnames=list(rows[0]))
                    writer.writeheader()
                    writer.writerows(rows)
                print(f"DONE {scenario} {seed} {method}: completed={summary['completed']} "
                      f"ticks={summary['ticks']} checks={verification['passed']}", flush=True)
    if not all(r["verification_passed"] for r in rows):
        raise SystemExit("one or more runs failed evidence verification")
