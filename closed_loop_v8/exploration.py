"""Private search knowledge and leased sectors; no target truth or global allocator."""
import copy,math
import numpy as np

def supports_continuous_patrol(scenario):
 return bool(scenario.get('vision_maintenance') or scenario.get('cooperation',{}).get('patrol_only'))

def perspective_visible(eye,forward,target,focal_mm=15.,max_range=18.,resolution=(960,540)):
 f=np.asarray(forward,dtype=float);f/=np.linalg.norm(f);v=np.asarray(target)-eye;depth=float(v@f)
 if depth<=.02 or np.linalg.norm(v)>max_range:return False
 right=np.cross(f,[0,0,1]);right/=np.linalg.norm(right);up=np.cross(right,f);half=depth*20.955/(2*focal_mm)
 return abs(v@right)<=half and abs(v@up)<=half*resolution[1]/resolution[0]

class SearchState:
 def __init__(self,actor,kind,fleet,settings,emit):
  self.id=actor;self.kind=kind;self.fleet=dict(fleet);self.cfg=settings;self.emit=emit
  self.sectors={s['id']:copy.deepcopy(s) for s in settings['sectors']};self.visited=set();self.leases={};self.goal=None;self.own=None;self.receipt=None;self.history=[];self.distance=0.;self._last_position=None;self.cruise_altitude=None
  self.pair=next((p for p in settings.get('patrol_pairs',[]) if actor in (p['air'],p['ground'])),None)
  self.pair_arrival=None;self.partner_report=None
  self.repeat_patrol=False;self.last_visit={}
  if self.pair:
   self.own_sector=self.pair['air_sector' if kind=='aerial' else 'ground_sector']
   self.peer_sector=self.pair['ground_sector' if kind=='aerial' else 'air_sector']
   self.partner=self.pair['ground' if kind=='aerial' else 'air']
 def candidates(self,now):
  if self.own is None:return []
  paired=self.pair and self.pair_arrival is None
  if paired and self.kind=='ground' and self.partner_report is None:return []
  if (not self.repeat_patrol and self.pair_arrival and self.cfg.get('reserved_scout')==self.id
      and max(1,len(self.history))>=self.cfg.get('scout_patrol_visits',1)):return []
  result=[]
  for sid,sector in self.sectors.items():
   if sector['kind']!=self.kind or (sid in self.visited and not self.repeat_patrol):continue
   if 'eligible_actors' in sector and self.id not in sector['eligible_actors']:continue
   if paired and sid!=self.own_sector:continue
   if not paired and sector.get('patrol_pair'):continue
   lease=self.leases.get(sid)
   if lease and lease['expires_at']>now and lease['owner']!=self.id:continue
   try:
    fn=self.cfg.get('distance_fn');cost=float(fn(self.own['position'][:2],sector['position'][:2]) if self.kind=='ground' and fn else math.dist(self.own['position'][:2],sector['position'][:2]))
   except ValueError:continue
   if cost<1.5:continue
   result.append(dict(copy.deepcopy(sector),own_path_cost=cost))
  if self.repeat_patrol:
   unvisited=[sector for sector in result if sector['id'] not in self.visited]
   if not unvisited:
    return sorted(result,key=lambda s:(self.last_visit.get(s['id'],-1.),s['own_path_cost'],s['id']))[:4]
   result=unvisited
  return sorted(result,key=lambda s:(s['own_path_cost'],s['id']))[:4]
 def select(self,sector_id,receipt,now):
  if not receipt or receipt.get('owner')!=self.id:raise ValueError('search receipt identity denied')
  if sector_id not in {s['id'] for s in self.candidates(now)}:raise ValueError('search sector unavailable or leased')
  self.claim_sector(sector_id,receipt,now)
 def claim_sector(self,sector_id,receipt,now):
  self.goal=sector_id;self.receipt=copy.deepcopy(receipt)
  lease={'owner':self.id,'sector_id':sector_id,'issued_at':now,'expires_at':now+self.cfg.get('lease_seconds',30.)}
  self.leases[sector_id]=lease;self.emit('SEARCH_CLAIM',{'lease':copy.deepcopy(lease),'response_id':receipt.get('response_id'),'summary':self.id+'认领未知搜索区 '+sector_id})
 def receive(self,message,now):
  source=message.get('source');body=message.get('body',{});kind=message.get('kind')
  if source not in self.fleet:return
  if kind=='SEARCH_CLAIM':
   lease=body.get('lease',{});sid=lease.get('sector_id')
   if sid not in self.sectors or lease.get('owner')!=source or self.sectors[sid]['kind']!=self.fleet[source] or lease.get('expires_at',-1)<=now or lease.get('issued_at',1e9)>now+.1:return
   existing=self.leases.get(sid)
   if not existing or existing['expires_at']<=now or (lease['issued_at'],source)<=(existing['issued_at'],existing['owner']):
    self.leases[sid]=copy.deepcopy(lease)
    if self.goal==sid and source!=self.id:self.goal=None
  elif kind=='SEARCH_REPORT':
   sid=body.get('sector_id');position=body.get('position');lease=self.leases.get(sid)
   if sid not in self.sectors or not position or not lease or lease['owner']!=source:return
   if math.dist(position[:2],self.sectors[sid]['position'][:2])>self.cfg.get('arrival_tolerance',.8):return
   self.visited.add(sid);self.last_visit[sid]=now
   if (self.pair and source==self.partner and sid==self.peer_sector and
       body.get('patrol_pair')==self.pair['id'] and body.get('recipient')==self.id):
    self.partner_report=dict(source=source,sector_id=sid,position=list(position),
                             received_at=now,response_id=body.get('response_id'))
 def advance(self,now,own):
  self.own=copy.deepcopy(own);position=own['position']
  if self.cruise_altitude is None:self.cruise_altitude=position[2]
  if self._last_position is not None:self.distance+=math.dist(position[:2],self._last_position)
  self._last_position=list(position[:2])
  if self.goal is None:return
  sector=self.sectors[self.goal];lease=self.leases[self.goal]
  if math.dist(position[:2],sector['position'][:2])<=self.cfg.get('arrival_tolerance',.8):
   body={'sector_id':self.goal,'position':list(position),'sim_time':now,'summary':self.id+'实际抵达并报告搜索区 '+self.goal}
   if self.pair and self.goal==self.own_sector:
    status='空中到区，请地面复核' if self.kind=='aerial' else '收到空中报告，已到点回传确认'
    body.update(patrol_pair=self.pair['id'],recipient=self.partner,
                summary=self.pair['id']+' · '+status,response_id=self.receipt['response_id'])
    self.pair_arrival=copy.deepcopy(body)
   self.visited.add(self.goal);self.last_visit[self.goal]=now;self.history.append(copy.deepcopy(body));self.emit('SEARCH_REPORT',body);self.goal=None
  elif lease['expires_at']-now<self.cfg.get('lease_seconds',30.)/2:
   lease['expires_at']=now+self.cfg.get('lease_seconds',30.);self.emit('SEARCH_CLAIM',{'lease':copy.deepcopy(lease),'summary':self.id+'续租搜索区 '+self.goal})
 def command(self):
  if self.goal is None:return {'skill':'hold','reason':'awaiting_search_choice'}
  target=list(self.sectors[self.goal]['position'])
  if self.kind=='aerial':target=[*target[:2],self.cruise_altitude]
  return {'skill':'move','target':target,'origin':copy.deepcopy(self.receipt),'role':'search','sector_id':self.goal}
 def snapshot(self):
  snapshot={'goal':self.goal,'visited':sorted(self.visited),'own_visits':len(self.history),'distance':self.distance,'visited_history':copy.deepcopy(self.history[-16:])}
  if self.pair:
   snapshot['paired_patrol']=dict(id=self.pair['id'],partner=self.partner,
                                 arrival=copy.deepcopy(self.pair_arrival),received=copy.deepcopy(self.partner_report))
  return snapshot


def patrol_pair_progress(pairs, actors):
 rows=[]
 for pair in pairs:
  air=actors[pair['air']].search;ground=actors[pair['ground']].search
  rows.append(dict(id=pair['id'],air=pair['air'],ground=pair['ground'],
                   air_arrival=air.pair_arrival,air_report=ground.partner_report,
                   ground_arrival=ground.pair_arrival,ground_report=air.partner_report))
 return dict(pairs=rows,confirmed=sum(bool(row['ground_report']) for row in rows),total=len(rows))

class SearchAudit:
 """Read-only operator/acceptance metrics. Never supplies goals to Actors."""
 def __init__(self,sectors):
  self.sectors=copy.deepcopy(sectors);self.trails={};self.discovery=None;self.lock=None
  self.visited={};self._searches={};self._visit_cursors={}
 def update(self,now,states,actors):
  for a,s in states.items():
   trail=self.trails.setdefault(a,[])
   if not trail or math.dist(trail[-1][:2],s['position'][:2])>.5:trail.append(list(s['position'][:2]));self.trails[a]=trail[-256:]
   if actors[a].search:
    search=actors[a].search
    self._searches[a]=search
    history=search.history
    for row in history[self._visit_cursors.get(a,0):]:self.visited[row['sector_id']]=dict(row,actor=a)
    self._visit_cursors[a]=len(history)
 def snapshot(self):
  return {'sectors':self.sectors,'visited':copy.deepcopy(self.visited),'visited_count':len(self.visited),'total':len(self.sectors),'discovery':copy.deepcopy(self.discovery),'lock':copy.deepcopy(self.lock),'trails':copy.deepcopy(self.trails),'actors':{a:s.snapshot() for a,s in self._searches.items()},'scope':'actual arrivals at model-selected search sectors; not pixel-complete visibility or online SLAM'}
