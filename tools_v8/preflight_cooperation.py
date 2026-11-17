"""Native physics preflight with explicit mock model decisions; never live proof."""
import argparse,json,subprocess,sys
from pathlib import Path

def main():
    p=argparse.ArgumentParser();p.add_argument('--config',required=True);p.add_argument('--output',required=True);p.add_argument('--gpu',type=int,default=1);p.add_argument('--worker',action='store_true');a=p.parse_args()
    if a.worker:
        from closed_loop_v8.cooperation_run import run_cooperation
        seconds=float(json.loads(Path(a.config).read_text()).get('mission_seconds',240));run_cooperation(a.config,a.output,mode='mock',seconds=seconds,gpu=a.gpu,port=31858)
    else:
        # Kit shutdown may end its Python process; accept in the non-Kit parent.
        subprocess.run([sys.executable,'-m','tools_v8.preflight_cooperation',*sys.argv[1:],'--worker'],check=True)
        from tools_v8.verify_cooperation_run import verify
        report=verify(a.output,live=False);(Path(a.output)/'native_preflight.json').write_text(json.dumps(report,indent=2));print('NATIVE_PREFLIGHT_PASSED',json.dumps(report),flush=True)
if __name__=='__main__':main()
