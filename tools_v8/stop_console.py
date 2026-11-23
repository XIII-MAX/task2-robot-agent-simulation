"""Stop only this project's Linux Agent, console and dedicated browser."""
import argparse
from datetime import datetime,timezone
import json
import os
from pathlib import Path
import signal
import socket
import time

MODULES={'closed_loop_v8.console':'console','closed_loop_v8.run_demo':'agent',
         'tools_v8.run_maintenance_live':'maintenance'}


def process_kind(project,cwd,args):
    """Require an exact module and project, never a substring process match."""
    project=Path(project).resolve()
    if Path(cwd).resolve()==project:
        for i,arg in enumerate(args[:-1]):
            if arg=='-m' and args[i+1] in MODULES:return MODULES[args[i+1]]
    base=project/'runs/console-browser-profile'
    profiles={'--user-data-dir='+str(base),'--user-data-dir='+str(base/socket.gethostname())}
    if args and Path(args[0]).name in ('chrome','google-chrome','google-chrome-stable') and profiles.intersection(args):
        return 'browser'
    return None


def processes(project):
    found={}
    for path in Path('/proc').iterdir():
        if not path.name.isdigit() or int(path.name)==os.getpid():continue
        try:
            if path.stat().st_uid!=os.getuid():continue
            if (path/'stat').read_text().rsplit(')',1)[1].split()[0]=='Z':continue
            args=(path/'cmdline').read_bytes().decode(errors='replace').strip('\0').split('\0')
            kind=process_kind(project,(path/'cwd').resolve(strict=True),args)
            if kind:found[int(path.name)]=kind
        except (OSError,ValueError,IndexError):continue
    return found


def send(project,pids,signum):
    # Recheck identity immediately before each signal, including force stop.
    for pid,kind in pids.items():
        if processes(project).get(pid)!=kind:continue
        try:os.kill(pid,signum)
        except ProcessLookupError:pass


def listening(port):
    with socket.socket() as sock:
        sock.settimeout(.25)
        return sock.connect_ex(('127.0.0.1',port))==0


def stop(project):
    project=Path(project).resolve();initial=processes(project)
    # SIGTERM ends model connections immediately; the console also performs
    # its normal worker cleanup. Do not wait for inference timeout/retries.
    send(project,initial,signal.SIGTERM)
    deadline=time.monotonic()+8
    while processes(project) and time.monotonic()<deadline:time.sleep(.15)
    forced=processes(project)
    send(project,forced,signal.SIGKILL)
    deadline=time.monotonic()+3
    while processes(project) and time.monotonic()<deadline:time.sleep(.1)
    remaining=processes(project)
    ports=[p for p in (31880,31859) if listening(p)]
    result={'stopped':not remaining and not ports,'time':datetime.now(timezone.utc).isoformat(),
            'processes_signaled':initial,'force_stopped_pids':list(forced),
            'remaining_project_pids':remaining,'listening_ports':ports,
            'note':'source assets, API configuration and recordings retained'}
    (project/'runs').mkdir(exist_ok=True)
    (project/'runs/desktop_stop.json').write_text(json.dumps(result,indent=2))
    print(json.dumps(result),flush=True)
    if not result['stopped']:raise RuntimeError('task2 shutdown incomplete; inspect runs/desktop_stop.json')
    return result


if __name__=='__main__':
    p=argparse.ArgumentParser();p.add_argument('--project',default=str(Path(__file__).resolve().parents[1]))
    stop(p.parse_args().project)
