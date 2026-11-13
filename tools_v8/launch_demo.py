"""Supervise native Isaac shutdown with explicit mission-result acceptance."""
import argparse
import json
from pathlib import Path
import subprocess
import sys


def check_summary(output,mode):
    if (Path(output)/'failure.json').exists():raise RuntimeError('Run has a failure marker; inspect failure.json')
    path=Path(output)/'summary.json'
    if not path.is_file():raise RuntimeError('No mission summary; native process exit alone is not acceptance')
    summary=json.loads(path.read_text())
    if summary.get('completed') is not True or summary.get('mode')!=mode:raise RuntimeError('Mission incomplete or mode mismatch')
    if mode=='live' and summary.get('model_live_verified') is not True:
        raise RuntimeError('Live model receipts missing')
    return summary


def main():
    p=argparse.ArgumentParser();p.add_argument('--config',required=True);p.add_argument('--output',required=True)
    p.add_argument('--mode',choices=('live','mock','rule_fallback'),default='live');p.add_argument('--seconds',type=float,default=60.)
    p.add_argument('--profiles','--llm-config',dest='profiles');p.add_argument('--port',type=int,default=31850)
    a=p.parse_args();out=Path(a.output)
    if out.exists():raise SystemExit('Choose a new output directory; previous evidence is preserved')
    out.parent.mkdir(parents=True,exist_ok=True)
    command=[sys.executable,'-u','-m','closed_loop_v8.run_demo','--config',a.config,'--output',str(out),
             '--mode',a.mode,'--seconds',str(a.seconds),'--port',str(a.port)]
    if a.profiles:command+=['--profiles',a.profiles]
    with out.with_suffix('.log').open('w') as log:
        result=subprocess.run(command,stdout=log,stderr=subprocess.STDOUT)
    if result.returncode:raise SystemExit(f'Child failed ({result.returncode}); inspect {out.with_suffix(".log")}')
    try:summary=check_summary(out,a.mode)
    except (RuntimeError,ValueError) as exc:raise SystemExit(str(exc)) from None
    print('ACCEPTED',a.mode,'completed',summary['completed'],flush=True)


if __name__=='__main__':main()
