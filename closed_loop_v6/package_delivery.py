import argparse
import hashlib
import json
import os
import zipfile
from pathlib import Path


def digest(path):
    h = hashlib.sha256()
    with Path(path).open("rb") as f:
        for chunk in iter(lambda:f.read(1024*1024),b""): h.update(chunk)
    return h.hexdigest()


def package(output,runs,extras):
    root = Path(__file__).resolve().parents[1]
    files = []
    for run in runs:
        files += [p for p in Path(run).rglob("*") if p.is_file()]
    files += [Path(p) for p in extras]
    files += [p for p in (root/"closed_loop_v5").rglob("*.py")]
    files += [p for p in (root/"closed_loop_v5"/"scenario_definitions").rglob("*.json")]
    files += [root/"closed_loop_v2"/"common.py",root/"closed_loop_v3"/"a2a.py",root/"closed_loop_v3"/"mcp_adapter.py",
              root/"closed_loop_v4"/"environment.py",root/"closed_loop_v4"/"scenarios.py",root/"closed_loop_v4"/"run_v4.py"]
    files = sorted({p.resolve() for p in files if p.exists() and "__pycache__" not in p.parts})
    secret = os.environ.get("XINGCHEN_API_KEY")
    if secret:
        for path in files:
            if path.suffix.lower() in (".json",".jsonl",".py",".md",".csv",".html",".js",".txt") and secret in path.read_text(encoding="utf-8",errors="ignore"):
                raise RuntimeError(f"credential detected in delivery file: {path}")
    manifest = []
    with zipfile.ZipFile(output,"w",zipfile.ZIP_DEFLATED,compresslevel=6) as z:
        for path in files:
            try: arc = path.relative_to(root)
            except ValueError: arc = Path("results")/path.name
            z.write(path,arc)
            manifest.append({"path":str(arc),"bytes":path.stat().st_size,"sha256":digest(path)})
        z.writestr("manifest.json",json.dumps(manifest,ensure_ascii=False,indent=2))
    with zipfile.ZipFile(output) as z:
        bad = z.testzip()
        if bad: raise RuntimeError(f"zip integrity failure: {bad}")
        count = len(z.namelist())
    result = {"output":str(output),"files":count,"bytes":Path(output).stat().st_size,"sha256":digest(output)}
    Path(str(output)+".sha256").write_text(result["sha256"]+"  "+Path(output).name+"\n")
    print(json.dumps(result,ensure_ascii=False,indent=2))


if __name__ == "__main__":
    parser = argparse.ArgumentParser(); parser.add_argument("--output",required=True)
    parser.add_argument("--runs",nargs="+",required=True); parser.add_argument("--extras",nargs="*",default=[])
    args = parser.parse_args(); package(args.output,args.runs,args.extras)
