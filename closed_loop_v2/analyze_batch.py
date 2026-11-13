import argparse
import csv
import json
import statistics
from collections import defaultdict
from pathlib import Path

from closed_loop_v2.common import write_json


def mean(values):
    return statistics.mean(values) if values else None


def read_rows(path):
    path = Path(path)
    if not path.exists():
        return []
    return [json.loads(line) for line in path.open(encoding="utf-8") if line.strip()]


def main(root):
    root = Path(root)
    runs = list(csv.DictReader((root/"runs.csv").open(encoding="utf-8")))
    numeric = ["seed", "ticks", "rescued", "decision_count", "replan_count", "takeover_count",
               "counterfactual_simulations", "calibrations_ground", "calibrations_aerial"]
    for row in runs:
        for key in numeric:
            row[key] = int(row[key])
        row["completed"] = row["completed"] == "True"
        row["verification_passed"] = row["verification_passed"] == "True"
        run_dir = root/f"{row['scenario']}_{row['seed']}_{row['method']}"
        message_count = blocked_count = 0
        for path in run_dir.glob("messages_*.jsonl"):
            for record in read_rows(path):
                message_count += 1
                blocked_count += record.get("status") == "partition_blocked"
        row["message_records"] = message_count
        row["partition_blocked_messages"] = blocked_count
        row["candidate_evaluations"] = sum(r["candidate_count"] for r in read_rows(run_dir/"predictions.jsonl"))
    fields = list(runs[0])
    with (root/"runs_enriched.csv").open("w", newline="", encoding="utf-8") as f:
        writer = csv.DictWriter(f, fieldnames=fields)
        writer.writeheader(); writer.writerows(runs)
    grouped = defaultdict(list)
    for row in runs:
        grouped[(row["scenario"], row["method"])].append(row)
    summaries = []
    for (scenario, method), items in sorted(grouped.items()):
        summaries.append({"scenario": scenario, "method": method, "runs": len(items),
                          "completion_rate": mean([r["completed"] for r in items]),
                          "rescue_rate": mean([r["rescued"]/6 for r in items]),
                          "mean_ticks": mean([r["ticks"] for r in items]),
                          "mean_decisions": mean([r["decision_count"] for r in items]),
                          "mean_takeovers": mean([r["takeover_count"] for r in items]),
                          "mean_counterfactuals": mean([r["counterfactual_simulations"] for r in items]),
                          "mean_candidate_evaluations": mean([r["candidate_evaluations"] for r in items]),
                          "mean_message_records": mean([r["message_records"] for r in items]),
                          "all_evidence_checks_passed": all(r["verification_passed"] for r in items)})
    with (root/"batch_summary.csv").open("w", newline="", encoding="utf-8") as f:
        writer = csv.DictWriter(f, fieldnames=list(summaries[0]))
        writer.writeheader(); writer.writerows(summaries)
    pairs = []
    for scenario in sorted({r["scenario"] for r in runs}):
        seeds = sorted({r["seed"] for r in runs if r["scenario"] == scenario})
        differences = []
        wins = ties = losses = 0
        for seed in seeds:
            wm = next(r for r in runs if r["scenario"] == scenario and r["seed"] == seed and r["method"] == "world_model")
            reactive = next(r for r in runs if r["scenario"] == scenario and r["seed"] == seed and r["method"] == "reactive")
            difference = reactive["ticks"]-wm["ticks"]
            differences.append(difference)
            if difference > 0: wins += 1
            elif difference < 0: losses += 1
            else: ties += 1
            pairs.append({"scenario": scenario, "seed": seed, "world_model_ticks": wm["ticks"],
                          "reactive_ticks": reactive["ticks"], "reactive_minus_world_model": difference,
                          "world_model_completed": wm["completed"], "reactive_completed": reactive["completed"],
                          "world_model_rescued": wm["rescued"], "reactive_rescued": reactive["rescued"]})
        pairs.append({"scenario": scenario, "seed": "MEAN", "world_model_ticks": mean([
            p["world_model_ticks"] for p in pairs if p["scenario"] == scenario and p["seed"] != "MEAN"]),
            "reactive_ticks": mean([p["reactive_ticks"] for p in pairs if p["scenario"] == scenario and p["seed"] != "MEAN"]),
            "reactive_minus_world_model": mean(differences), "min_difference": min(differences),
            "max_difference": max(differences), "world_model_wins": wins, "ties": ties,
            "world_model_losses": losses})
    with (root/"paired_comparison.csv").open("w", newline="", encoding="utf-8") as f:
        writer = csv.DictWriter(f, fieldnames=list(dict.fromkeys(k for row in pairs for k in row)))
        writer.writeheader(); writer.writerows(pairs)
    write_json(root/"analysis.json", {"runs": len(runs), "all_checks_passed": all(r["verification_passed"] for r in runs),
               "scenarios": sorted({r["scenario"] for r in runs}), "seeds_per_scenario": len(runs)//(2*len({r["scenario"] for r in runs}))})
    print(json.dumps({"runs": len(runs), "all_checks_passed": all(r["verification_passed"] for r in runs),
                      "summary": summaries}, ensure_ascii=False, indent=2))


if __name__ == "__main__":
    parser = argparse.ArgumentParser()
    parser.add_argument("root")
    args = parser.parse_args()
    main(args.root)
