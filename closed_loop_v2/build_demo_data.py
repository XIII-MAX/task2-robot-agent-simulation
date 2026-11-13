import argparse
import json
from pathlib import Path


def rows(path):
    return [json.loads(line) for line in Path(path).open(encoding="utf-8") if line.strip()]


if __name__ == "__main__":
    parser = argparse.ArgumentParser()
    parser.add_argument("run_dir")
    parser.add_argument("--output", required=True)
    args = parser.parse_args()
    run = Path(args.run_dir)
    data = {"snapshots": rows(run/"snapshots.jsonl"),
            "decisions": rows(run/"decisions.jsonl"),
            "events": rows(run/"orchestrator.jsonl"),
            "summary": json.loads((run/"summary.json").read_text()),
            "verification": json.loads((run/"verification.json").read_text())}
    Path(args.output).write_text("window.CLOSED_LOOP_DATA = "+json.dumps(data, ensure_ascii=False,
                               separators=(",", ":"))+";", encoding="utf-8")
    print(json.dumps({"output": args.output, "snapshots": len(data["snapshots"]),
                      "decisions": len(data["decisions"]), "events": len(data["events"]),
                      "final_tick": data["summary"]["ticks"]}, ensure_ascii=False))
