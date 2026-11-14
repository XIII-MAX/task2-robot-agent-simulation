"""Incremental telemetry and time-correct public communication messages."""
import json
from pathlib import Path
import threading


class JsonlCache:
    def __init__(self):self.files={};self.lock=threading.Lock()
    def retain(self,paths):
        keys={str(Path(p)) for p in paths}
        with self.lock:self.files={k:v for k,v in self.files.items() if k in keys}
    def read(self,path):
        path=Path(path)
        with self.lock:
            try:stat=path.stat()
            except OSError:return []
            key=str(path);entry=self.files.get(key)
            if entry is None or entry['inode']!=stat.st_ino or stat.st_size<entry['offset'] or (stat.st_size==entry['offset'] and stat.st_mtime_ns!=entry.get('mtime')):
                entry={'inode':stat.st_ino,'offset':0,'rows':[]};self.files[key]=entry
            if stat.st_size>entry['offset']:
                with path.open('rb') as stream:
                    stream.seek(entry['offset']);data=stream.read()
                complete=data.rfind(b'\n')+1
                for line in data[:complete].splitlines():
                    try:entry['rows'].append(json.loads(line))
                    except (ValueError,UnicodeError):continue
                entry['offset']+=complete
            entry['mtime']=stat.st_mtime_ns
            return entry['rows'].copy()


def communications(events,sim_time,actor=None,limit=80):
    result=[]
    for event in events:
        if event.get('event')!='a2a_neighbor_message' or event.get('sim_time',float('inf'))>sim_time:continue
        source,destination=event.get('source'),event.get('destination')
        if actor and actor not in (source,destination):continue
        # Actual A2A envelopes carry the payload in parts[].data. The inbox
        # canonicalizes those fields, whereas the delivery log keeps the wire form.
        payload={k:event[k] for k in ('message','objects') if k in event}
        for part in event.get('parts',[]):
            if isinstance(part.get('data'),dict):
                for field in ('message','objects'):
                    if field not in payload and field in part['data']:payload[field]=part['data'][field]
        text=payload.get('message')
        if not text:
            objects=payload.get('objects',[])
            text='共享目标：'+'、'.join(str(o.get('id','目标'))+'（'+str(o.get('status','未知'))+'）' for o in objects) if objects else '邻域协作消息'
        result.append({'id':event.get('messageId'),'source':source,'destination':destination,
                       'sim_time':event['sim_time'],'text':str(text)[:1000]})
    return result[-limit:]
