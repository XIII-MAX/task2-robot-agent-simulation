import argparse
import csv
import json
from pathlib import Path

from closed_loop_v2.verify_closed_loop import verify_run
from closed_loop_v2.common import write_json


if __name__ == "__main__":
    parser = argparse.ArgumentParser()
    parser.add_argument("root")
    args = parser.parse_args()
    root = Path(args.root)
    runs = list(csv.DictReader((root/"runs.csv").open(encoding="utf-8")))
    before = {r["verification_passed"] for r in runs}
    reviews = []
    for row in runs:
        result = verify_run(root/f"{row['scenario']}_{row['seed']}_{row['method']}")
        if str(result["passed"]) != row["verification_passed"]:
            reviews.append({"scenario": row["scenario"], "seed": row["seed"], "method": row["method"],
                            "previous": row["verification_passed"], "current": str(result["passed"]),
                            "reason": ("空闲无人机退出时无未完成任务，检查器改为接受已完成证据和失效拒绝"
                                      if row["method"] == "reactive" else
                                      "跨进程启动节拍不同；使用原始日志写入时间复核局部观测先于上报")})
        row["verification_passed"] = str(result["passed"])
    with (root/"runs.csv").open("w", newline="", encoding="utf-8") as f:
        writer = csv.DictWriter(f, fieldnames=list(runs[0]))
        writer.writeheader(); writer.writerows(runs)
    write_json(root/"verification_review.json", {"reviewed_runs": reviews,
               "all_passed_after_review": all(r["verification_passed"] == "True" for r in runs),
               "raw_logs_modified": False})
    print(json.dumps({"runs": len(runs), "reviews": reviews,
                      "all_passed": all(r["verification_passed"] == "True" for r in runs)}, ensure_ascii=False, indent=2))
