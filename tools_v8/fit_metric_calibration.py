"""Validate measured controls; never synthesize missing real measurements."""
import argparse,json
from pathlib import Path
from closed_loop_v8.metric_calibration import fit_metric_calibration

if __name__=='__main__':
    p=argparse.ArgumentParser();p.add_argument('--references',required=True);p.add_argument('--source-sha256',required=True);p.add_argument('--output',required=True)
    a=p.parse_args();result=fit_metric_calibration(json.loads(Path(a.references).read_text(encoding='utf-8-sig')),a.source_sha256)
    out=Path(a.output);out.parent.mkdir(parents=True,exist_ok=True)
    if out.exists():raise FileExistsError(out)
    out.write_text(json.dumps(result,indent=2));print(result['status'])
