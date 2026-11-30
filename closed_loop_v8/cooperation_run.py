"""Joint-task runner: models negotiate; private actors control; judge evaluates."""
import copy,hashlib,json,math,time
from concurrent.futures import ThreadPoolExecutor
from itertools import count
from pathlib import Path
from .acceptance import validate_mission_assets
from .cooperation import CooperativeActor,ContainmentJudge,LocalRouter
from .cooperation_models import CooperativeModel
from .model_config import load_settings
from .recording import Recorder

def atomic_json(path,data):
    path=Path(path);temporary=path.with_suffix('.tmp.json');temporary.write_text(json.dumps(data,ensure_ascii=False,allow_nan=False));temporary.replace(path)

def latest_proposal(views):
    proposals=[v['proposal'] for v in views.values() if v.get('proposal')]
    return max(proposals,key=lambda p:(p.get('epoch',0),p.get('id','')),default=None)

def shared_task(actor,patrol_only=False):
    if patrol_only:
        return {'task_id':'PATROL','mission':'空地联合分区巡检','instruction':'完成配对区空地交接，再从可达候选区认领巡检点并报告实际到访。','capabilities':['search','communicate']}
    return {'task_id':'C1','mission':'搜索并联合围控仿真移动载荷','instruction':'只依据自身观测和邻域消息协商角色。数据过期立即暂停；全部必要成员确认并就位才能联合执行。','capabilities':['search','offer','track'] if actor.startswith('U') else ['search','offer','contain']}

def public_snapshot(cfg,actors,drivers,pending,commands,states,target,metrics,router,now,decisions,fault,completed):
    patrol_only=bool(cfg.get('cooperation',{}).get('patrol_only'))
    views={a:x.snapshot() for a,x in actors.items()};known=any(x.known_target for x in actors.values())
    proposal=metrics.get('proposal') or latest_proposal(views)
    phase='completed' if completed else 'holding' if metrics.get('enclosed') else 'reforming' if fault and proposal else 'paused' if any(v['phase']=='paused' for v in views.values()) else 'forming' if proposal else 'bidding' if known else 'searching'
    mission={'phase':phase,'proposal':copy.deepcopy(proposal),'target':copy.deepcopy(target) if known else None,'metrics':copy.deepcopy(metrics),
             'fault_injected':bool(fault),'roles':proposal['members'] if proposal else {},'ready_count':sum(v['ready'] for v in views.values()),
             'required_count':4,'source':'private Agent contracts, measured native poses, simulated semantic perception and simulated neighbor transport'}
    rows={}
    for a,actor in actors.items():
        command=commands.get(a,{});role=views[a]['role'];receipt=actor.receipts[-1] if actor.receipts else None
        skill='track_target' if role=='tracker' else 'joint_control' if role else 'search' if actor.started else 'stop'
        rows[a]={'task':shared_task(a,patrol_only),'received':True,'received_at':0.,'pending':a in pending,'cooperation':views[a],
                 'decision':{'explanation':actor.last_explanation,'sim_time':getattr(actor,'decision_time',0.),'model_receipt':receipt} if receipt else None,
                 'action':{'skill':skill,'status':'running' if command.get('skill')=='move' else 'succeeded','args':{'target':command.get('target')} if command.get('target') else {},'reason':command.get('reason','')}}
    frame={'sim_time':now,'agents':copy.deepcopy(states),'actions':{a:r['action'] for a,r in rows.items()},'objects':{'T1':target} if known else {},'cooperation_mission':mission}
    return {'actors':rows,'frame':frame,'communications':copy.deepcopy(router.public_messages[-60:]),'decision_count':decisions,'patrol':{},'tasks':{a:r['task'] for a,r in rows.items()}}

def run_cooperation(config,output,mode='live',seconds=360.,profiles=None,port=31859,mission=None,keep_viewer=False,session=None,adapter_factory=None,gpu=None,*,continuous_patrol=False):
    from .run_demo import EventLog
    from .cooperation_adapter import CooperationAdapter
    from .exploration import patrol_pair_progress,supports_continuous_patrol
    from .isaac_environment import IsaacEnvironment
    from .patrol_maintenance import ACTORS as MAINTENANCE_ACTORS, PatrolMaintenance, enabled as maintenance_enabled
    from .patrol_commands import PatrolCommands
    from .scene_automation import NavigationError
    from .skills import SkillGateway
    config=Path(config);cfg=json.loads(config.read_text());validate_mission_assets(cfg);cfg['require_nurec']=True
    if gpu is not None:cfg['active_gpu']=int(gpu)
    cfg.update(interactive_view=True,follow_camera_agents=[]);settings=cfg['cooperation'];out=Path(output)
    patrol_only=bool(settings.get('patrol_only'))
    out.mkdir(parents=True,exist_ok=False);log=EventLog(out/'events.jsonl');recorder=Recorder(out,mode);fleet={a:'aerial' if a.startswith('U') else 'ground' for a in cfg['starts']}
    profiles_config=load_settings(profiles) if mode=='live' else None
    drivers={a:CooperativeModel(a,fleet,profiles_config.for_agent(a,mode) if profiles_config else None,log,mode,
                                history_turns=12 if continuous_patrol else None) for a in fleet}
    manifest={'mode':mode,'scene':cfg,'robots':list(fleet),'tasks':{a:shared_task(a,patrol_only) for a in fleet},'mission':mission or cfg.get('mission','联合围控'),
              'scene_config_sha256':hashlib.sha256(config.read_bytes()).hexdigest(),'source_sha256':{n:hashlib.sha256((Path(__file__).parent/n).read_bytes()).hexdigest() for n in ('cooperation.py','cooperation_adapter.py','cooperation_models.py','cooperation_run.py',*(['exploration.py','controllers.py'] if settings.get('exploration') else []),*(['clear_core.py'] if settings.get('exploration',{}).get('clear_core') else []),*(['factory_roads.py','road_navigation.py','scene_automation.py','isaac_adapter.py'] if cfg.get('long_road_navigation') else []))},'model_profiles':{a:{'provider':d.client.profile.provider,'model':d.client.model} if d.client else {'provider':'MOCK_ONLY','model':'SCRIPTED_PREFLIGHT'} for a,d in drivers.items()}}
    atomic_json(out/'manifest.json',manifest);adapter=None;environment=None;pool=ThreadPoolExecutor(max_workers=len(fleet));pending={};commands={};last_motion={};motion_retry_at={};decisions=0;errors=0;started=time.monotonic()
    faults=None;first_joint=None;initial_tracker=None;pause_observed=False;tracker_changed=False;completed=False;last_metrics={};evidence=[];last_frame=-1;last_views={};search_audit=None;discovery_evidence=None;director_mission=None
    maintenance = None
    viewer_retained = False
    vision = None
    visual_finish_at = None
    visual_config = cfg.get('vision_maintenance')
    observation_coverage = None
    if continuous_patrol and not supports_continuous_patrol(cfg):
        raise ValueError('continuous patrol requires a patrol scenario')
    if patrol_only and not settings.get('exploration'):
        raise ValueError('patrol-only requires search sectors')
    manifest['continuous_patrol'] = continuous_patrol
    resumed_at = None
    model_failures = {}
    model_retry_at = {}
    patrol_pairs = settings.get('exploration',{}).get('patrol_pairs',[])
    patrol_progress = None
    paired_patrol_logged = False
    try:
        if session is not None and session.get('adapter') is not None and isinstance(session['adapter'],CooperationAdapter):
            adapter=session['adapter'];adapter.output_dir=out;adapter.reset_episode();warm=True
            atomic_json(out/'import_audit.json',adapter.import_audit)
        else:
            adapter=(adapter_factory or CooperationAdapter)(cfg,out);warm=False
            if session is not None:session['adapter']=adapter
        if maintenance_enabled(cfg):
            maintenance = PatrolMaintenance(adapter, mode, profiles, log,
                                            interaction_asset=(visual_config or {}).get('interaction_asset'))
            adapter.patrol_maintenance = maintenance
            for source in ('patrol_maintenance.py','maintenance.py','maintenance_site.py'):
                manifest['source_sha256'][source] = hashlib.sha256(Path(__file__).with_name(source).read_bytes()).hexdigest()
        if visual_config:
            from .lane_vision import LaneVision
            if mode != 'live' or not maintenance or not profiles_config:
                raise ValueError('visual maintenance requires configured live vision and physical maintenance')
            vision = LaneVision(adapter, maintenance, out,
                                profiles_config.for_vision(visual_config['scout'],mode),log)
            manifest['source_sha256']['lane_vision.py'] = hashlib.sha256(Path(__file__).with_name('lane_vision.py').read_bytes()).hexdigest()
            if visual_config.get('interaction_asset'):
                asset_source = Path(__file__).with_name('interaction_asset.py')
                manifest['source_sha256'][asset_source.name] = hashlib.sha256(asset_source.read_bytes()).hexdigest()
            if visual_config.get('air_scout'):
                from .air_ground_evidence import AirGroundEvidence
                air = visual_config['air_scout']
                if not any(row['air']==air and row['ground']==vision.scout for row in patrol_pairs):
                    raise ValueError('visual handoff requires a configured air-ground pair')
                vision.air = AirGroundEvidence(vision, air, profiles_config.for_vision(air,mode))
                path = Path(__file__).with_name('air_ground_evidence.py')
                manifest['source_sha256'][path.name] = hashlib.sha256(path.read_bytes()).hexdigest()
        manifest['native_physics']=bool(adapter.native_physics);atomic_json(out/'manifest.json',manifest)
        atomic_json(out/'startup.json',{'ready':True,'warm':warm,'ready_seconds':time.monotonic()-started,'phase':'联合围控场景已就绪'})
        actor_settings={k:copy.deepcopy(v) for k,v in settings.items() if k not in ('arena','activate_at','target_id','director','fault_after_joint_seconds','observation_fault_duration')}
        # Operator-only deployment provenance includes the hidden target used
        # by scenario generation. It must never enter a private Actor config.
        if actor_settings.get('exploration'):actor_settings['exploration'].pop('factory_ground',None)
        distance_cache={}
        def distance(start,goal):
            nav=adapter.surface_map
            key=(nav.cell(start),nav.cell(goal)) if hasattr(nav,'cell') else (tuple(start),tuple(goal))
            if key not in distance_cache:
                route=nav.plan(start,goal,kind='ground');distance_cache[key]=sum(math.dist(a[:2],b[:2]) for a,b in zip(route,route[1:]))
                if len(distance_cache)>5000:distance_cache.pop(next(iter(distance_cache)))
            return distance_cache[key]
        actor_settings['distance_fn']=distance
        if cfg.get('long_road_navigation'):
            from .road_navigation import RoadDistance
            actor_settings['distance_fn']=RoadDistance(adapter.surface_map,cache_size=256)
        actors={a:CooperativeActor(a,k,fleet,actor_settings,log) for a,k in fleet.items()};router=LocalRouter(fleet,log,radius=settings.get('neighbor_radius',12.));judge=ContainmentJudge(settings)
        if patrol_only and continuous_patrol and not visual_config:
            for actor in actors.values():
                actor.search.repeat_patrol=True
        if settings.get('exploration'):
            from .exploration import SearchAudit
            search_audit=SearchAudit(settings['exploration']['sectors'])
            if settings['exploration'].get('observation_coverage'):
                from .observation_coverage import ObservationCoverage
                observation_coverage = ObservationCoverage(adapter, search_audit.sectors)
        gateway=SkillGateway(adapter,{},cfg['bounds']);environment=IsaacEnvironment(gateway,cfg.get('sensor_radius',{'ground':2.,'aerial':6.}),mission_policy=cfg)
        operator = PatrolCommands(out.parent.name, actors, adapter, vision, pending, log, maintenance) if patrol_only or vision else None
        if operator:
            def operator_command(body):
                order = operator.dispatch(body, gateway.now)
                last_motion.pop(order['actor'], None)
                motion_retry_at.pop(order['actor'], None)
                return order
            environment.operator_command = operator_command
        environment.serve(port)
        if session is not None:environment.restart_root=Path(__file__).resolve().parents[1]/'runs'
        if patrol_only:
            for driver in drivers.values():
                if driver.client:driver.client.cancel_requested=environment.mission_stop
            if vision:
                vision.client.cancel_requested=environment.mission_stop
                if vision.air:
                    vision.air.client.cancel_requested=environment.mission_stop
                maintenance.cancel_requested=environment.mission_stop
        for a in fleet:log.write(event='task_received',agent_id=a,sim_time=0.,task=shared_task(a,patrol_only))
        for frame in count() if continuous_patrol else range(int(seconds*30)):
            now=frame/30;last_frame=frame;adapter.cooperation_time=now;adapter.sensor_time=now;gateway.now=now
            environment.process_requests()
            if environment.stop_requested or environment.mission_stop.is_set():break
            states={a:adapter.state(a) for a in fleet};router.deliver(actors,states,now)
            if search_audit:adapter.camera_estimates={a:copy.deepcopy(x.known_target) for a,x in actors.items() if x.known_target}
            for a,future in list(pending.items()):
                if not future.done():continue
                pending.pop(a)
                if operator and future in operator.invalidated:
                    operator.invalidated.remove(future)
                    if not future.cancelled() and future.exception() is None:
                        drivers[a].feedback({'status':'canceled','reason':'operator took over this robot'})
                    continue
                try:
                    decision=future.result();decisions+=1;actors[a].last_explanation=decision['explanation'];actors[a].decision_time=now
                    model_failures.pop(a,None);model_retry_at.pop(a,None)
                    log.write(event='agent_decision_received',agent_id=a,sim_time=now,explanation=decision['explanation'],requested_tools=[decision['name']],model_receipt=decision['receipt'])
                    try:result=actors[a].apply_model_call(decision['name'],decision['args'],decision['receipt'],now)
                    except ValueError as error:
                        result={'status':'rejected','reason':str(error)};log.write(event='cooperation_decision_rejected',agent_id=a,sim_time=now,reason=str(error))
                    drivers[a].feedback(result)
                except Exception as error:
                    errors+=1;log.write(event='cooperation_model_error',agent_id=a,sim_time=now,error_type=type(error).__name__)
                    if continuous_patrol:
                        model_failures[a]=model_failures.get(a,0)+1
                        model_retry_at[a]=now+min(30.,2.**min(model_failures[a],5))
                    elif errors>3:raise RuntimeError('joint-task model errors exceeded budget') from error
            for a,actor in actors.items():
                visible=adapter.observe_target(a,now) if frame%3==0 else None
                if visible and (not maintenance or actor.started):
                    log.write(event='native_target_observation',agent_id=a,sim_time=now,observation=copy.deepcopy(visible))
                    if search_audit and search_audit.discovery is None:
                        search_audit.discovery={'observer':a,'sim_time':now,'observation':copy.deepcopy(visible),'search_before_detection':{id:x.search.snapshot() for id,x in actors.items()}}
                        adapter.observer_actor=a;log.write(event='wide_search_target_discovered',**search_audit.discovery)
                    if search_audit and fleet[a]=='aerial' and actors[a].snapshot().get('lock_valid') and search_audit.lock is None:
                        search_audit.lock={'observer':a,'sim_time':now};log.write(event='wide_search_air_lock',sim_time=now,agent_id=a)
                    if maintenance and maintenance.phase == 'standby':
                        maintenance.deploy(visible, actor.start_receipt, states, now, frame)
                if maintenance:
                    command = actor.advance(now, states[a], visible, maintenance_pending=not maintenance.complete)
                    hold_zone = vision and vision.report and not vision.passed
                    if (fleet[a] == 'ground' and maintenance.phase != 'standby'
                            and (not maintenance.complete or hold_zone)
                            and maintenance.affects(states[a]['position'],command.get('target'))):
                        command = {'skill': 'hold', 'reason': 'waiting_for_h1_passage_report'}
                else:
                    command = actor.advance(now, states[a], visible)
                if vision and not vision.passed and vision.phase!='patrolling':
                    if a == vision.scout:
                        command = vision.command(actor)
                if operator:
                    command = operator.override(a, command, states[a], now)
                    if command.get('reason') == 'waiting_for_h1_passage_report':
                        operator.motion_status(a, 'yielding', now)
                commands[a] = command
                if command['skill']=='move':
                    target=command['target'];previous=last_motion.get(a)
                    if now>=motion_retry_at.get(a,0.) and (previous is None or len(previous)!=len(target) or math.dist(previous,target)>.025):
                        try:
                            accepted=adapter.move_exact(a,target)
                        except NavigationError:
                            if not operator or not operator.active(a):
                                raise
                            adapter.stop(a)
                            actors[a].search.goal = None
                            operator.motion_status(a, 'blocked', now)
                            accepted = False
                        if accepted is False:
                            last_motion.pop(a,None);motion_retry_at[a]=now+.5
                            if operator:operator.motion_status(a, 'yielding', now)
                            log.write(event='cooperation_control_blocked',agent_id=a,sim_time=now,target=target,retry_after=.5)
                        else:
                            last_motion[a]=list(target);motion_retry_at.pop(a,None)
                            if operator:operator.motion_status(a, 'moving', now)
                            log.write(event='cooperation_control',agent_id=a,sim_time=now,target=target,role=command.get('role'),proposal_id=command.get('proposal_id'),model_receipt=command.get('origin'))
                elif a in last_motion or a in motion_retry_at:
                    adapter.stop(a);last_motion.pop(a,None);motion_retry_at.pop(a,None)
                router.publish(a,actor.drain_outbox(),states,now)
                lane_busy = vision and a == vision.scout and actor.started and not vision.passed and vision.phase!='patrolling'
                manual = operator and operator.active(a)
                request = None if manual or lane_busy or a in pending or now<model_retry_at.get(a,0.) else actor.model_request(now)
                if request:
                    if vision and a == vision.scout and not actor.started:
                        request['observation']['assigned_lane_inspection'] = {
                            'station_xy': vision.station.tolist(),
                            'task': ('本组空地交接完成后，' if patrol_pairs else '')+'走到通道观察位并提交原生相机画面核对是否占道。'}
                    if maintenance and maintenance.complete and a in maintenance.receivers:
                        request['observation']['maintenance_notice'] = maintenance.messages[-1]
                    if not continuous_patrol and sum(d.decisions for d in drivers.values())>=settings.get('max_model_decisions',80):raise RuntimeError('joint-task model decision budget exhausted')
                    if search_audit:log.write(event='wide_search_model_observation',agent_id=a,sim_time=now,observation=copy.deepcopy(request['observation']))
                    pending[a]=pool.submit(drivers[a].decide,copy.deepcopy(request),frame)
            proposal=None if patrol_only else latest_proposal({a:x.snapshot() for a,x in actors.items()})
            if proposal:adapter.observer_actor=proposal['members']['tracker']
            if search_audit:
                known=any(x.known_target for x in actors.values());target_now=adapter.target_state() if known else None;adapter.tracker_id=proposal['members']['tracker'] if proposal else None
                extent=max((math.dist(states[a]['position'][:2],target_now['position'][:2]) for r,a in proposal['members'].items() if r!='tracker'),default=0.) if proposal else 0.
                director_mission={'phase':'forming' if proposal else 'searching','proposal':proposal,'target':target_now,'ground_max_distance':extent,'patrol_resumed_at':resumed_at}
                adapter.direct_view(director_mission)
            stride = cfg.get('record_stride', 6)
            if (resumed_at is not None and now-resumed_at>=60) or (patrol_only and continuous_patrol and now>=60):
                stride = max(stride, 30)
            if maintenance and maintenance.phase in ('dispatching', 'deploying', 'starting', 'approach'):
                stride = min(stride, 6)
            record = frame % stride == 0
            adapter.tick(render=record);timestamp=now+1/30;adapter.sensor_time=timestamp
            if maintenance:
                maintenance.advance(timestamp, frame)
            states={a:adapter.state(a) for a in fleet}
            if patrol_pairs:
                patrol_progress=patrol_pair_progress(patrol_pairs,actors)
                if not paired_patrol_logged and patrol_progress['confirmed']==patrol_progress['total']:
                    log.write(event='paired_patrol_completed',sim_time=timestamp,**patrol_progress)
                    paired_patrol_logged = True
            if vision:
                if vision.air and vision.phase=='patrolling' and actors[vision.air.robot].search.pair_arrival:
                    vision.prepare_fixture()
                    vision.air.advance(timestamp,frame,states,actors)
                if patrol_pairs:
                    air_ready = not vision.air or vision.air.phase in ('delivered','clear','uncertain')
                    if vision.phase=='patrolling' and air_ready and all(actor.started for actor in actors.values()):
                        visits = len(actors[vision.scout].search.history)
                        if visits>=settings['exploration'].get('scout_patrol_visits',1) and any(
                                row['ground']==vision.scout and row['ground_report'] for row in patrol_progress['pairs']):
                            vision.phase='approaching'
                            log.write(event='lane_patrol_handoff',sim_time=timestamp,scout=vision.scout,
                                      air_evidence=vision.air.phase if vision.air else None)
                vision.advance(timestamp,frame,actors[vision.scout],states)
                if continuous_patrol and vision.passed:
                    if resumed_at is None:
                        resumed_at=timestamp
                        for actor in actors.values():
                            if actor.search:
                                actor.search.repeat_patrol=True
                        log.write(event='fleet_patrol_resumed',sim_time=timestamp,scout=vision.scout,
                                  reason='incident_resolved' if vision.report else 'lane_confirmed_clear')
                    if vision.report:
                        maintenance.advance_patrol(timestamp,frame,states)
            target=adapter.target_state()
            if target:
                target['sim_time']=timestamp
            for actor in actors.values():actor.now=timestamp
            views={} if patrol_only else {a:x.snapshot() for a,x in actors.items()}
            metrics = (dict(enclosed=False, complete=False, hold_seconds=0., reason='patrol_only' if patrol_only else 'visual_lane_inspection') if vision or patrol_only
                       else judge.update(timestamp, states, target['position'], views,
                                         allow_hold=maintenance is None or maintenance.complete))
            last_metrics=metrics;last_views=views
            if metrics['enclosed'] and first_joint is None:
                first_joint=timestamp;initial_tracker=metrics['proposal']['members']['tracker'];log.write(event='cooperation_first_joint_hold',sim_time=timestamp,proposal=metrics['proposal'])
            if first_joint is not None and faults is None and timestamp-first_joint>=settings.get('fault_after_joint_seconds',3.):
                faults={'source':initial_tracker,'started':timestamp,'until':timestamp+settings.get('observation_fault_duration',15.)};router.drop_observations_from[initial_tracker]=faults['until']
                log.write(event='cooperation_observation_fault_injected',sim_time=timestamp,**faults)
            pause_observed=pause_observed or any(a.pause_count for a in actors.values())
            if metrics.get('proposal') and initial_tracker:tracker_changed=tracker_changed or metrics['proposal']['members']['tracker']!=initial_tracker
            completed=bool(metrics['complete'] and faults and pause_observed and tracker_changed)
            if vision and vision.passed and not continuous_patrol:
                if visual_finish_at is None:
                    visual_finish_at = timestamp + 1.5
                completed = (timestamp >= visual_finish_at and all(actor.started for actor in actors.values())
                             and (not patrol_pairs or paired_patrol_logged))
            if search_audit:
                search_audit.update(timestamp,states,actors)
                if observation_coverage and frame % 60 == 0:
                    observation_coverage.update(states)
                if patrol_only and not vision and not continuous_patrol:
                    completed = len(search_audit.visited)==len(search_audit.sectors) and (not patrol_pairs or paired_patrol_logged)
            if record or completed:
                public=public_snapshot(cfg,actors,drivers,pending,commands,states,target,metrics,router,timestamp,decisions,faults,completed)
                if patrol_only:
                    patrol=public['frame']['cooperation_mission']
                    patrol['source']='native arrivals, independent Agent choices and bounded neighbor reports'
                    patrol['continuous_patrol']=dict(enabled=continuous_patrol,resumed_at=None)
                    if patrol_progress:patrol['paired_patrol']=patrol_progress
                    for actor,row in public['actors'].items():
                        goal=row['cooperation']['search']['goal']
                        if goal:
                            row['task']=public['tasks'][actor]=dict(row['task'],task_id=goal,waypoint=commands[actor].get('target'))
                if maintenance:
                    maintenance.enrich(public, timestamp)
                if vision:
                    lane = public['frame']['cooperation_mission']
                    lane.update(vision=vision.snapshot(), target=vision.report,
                                source='native robot RGB, live vision model, calibrated PhysX range and same-object actions')
                    lane['continuous_patrol'] = dict(enabled=continuous_patrol, resumed_at=resumed_at)
                    if vision.report:
                        lane['incident_status'] = ('resolved' if vision.phase=='verified' else
                                                   'awaiting_visual_recheck' if maintenance.complete else
                                                   'grasped' if maintenance.grasp_verified else
                                                   'confirmed_by_h1' if maintenance.h1_confirmed else 'awaiting_h1')
                    if patrol_progress:
                        lane['paired_patrol']=patrol_progress
                    if vision.report:
                        public['frame']['objects'][vision.report['id']] = vision.report
                    if resumed_at is not None:
                        for actor, row in public['actors'].items():
                            search = row.get('cooperation', {}).get('search')
                            if not search:
                                continue
                            sector = search['goal']
                            task = dict(task_id=sector or 'PATROL', mission='持续分区巡检',
                                        instruction=f'前往 {sector}，到点后向邻域回报。' if sector else '等待 Agent 认领可达的下一巡检分区。')
                            row['task'] = public['tasks'][actor] = task
                    elif patrol_pairs:
                        for pair in patrol_progress['pairs']:
                            if patrol_only and pair['ground_report']:
                                continue
                            for actor, instruction in (
                                (pair['air'],'在本组巡检点采集空中观测并向配对地面车回报。'),
                                (pair['ground'],'收到本组无人机回报后前往同一区域，从地面确认并回传。'),
                            ):
                                task=dict(task_id=pair['id'],mission='空地联合巡检',instruction=instruction)
                                public['actors'][actor]['task']=public['tasks'][actor]=task
                    row = public['actors'][vision.scout]
                    if vision.phase!='patrolling' and resumed_at is None:
                        row['task'] = dict(task_id='C1', mission='通道视觉巡检',
                                           instruction='到观察位提交原生相机画面；融合测距确认异常，清障后复拍。',
                                           waypoint=vision.station.tolist())
                        public['tasks'][vision.scout] = row['task']
                    if vision.last and resumed_at is None:
                        row['decision'] = dict(explanation=vision.last['reason'], sim_time=timestamp,
                                               model_receipt=vision.last['receipt'])
                        public['decision_count'] += len(vision.shots)
                    if vision.air and vision.air.last and resumed_at is None:
                        observation = vision.air.last
                        public['actors'][vision.air.robot]['decision'] = {
                            'explanation': observation['reason'], 'sim_time': observation['sim_time'],
                            'model_receipt': observation['receipt']}
                if search_audit:
                    search_proof=search_audit.snapshot()
                    if observation_coverage:
                        search_proof['observation_coverage'] = observation_coverage.snapshot()
                    public['frame']['search_mission']=search_proof
                    public['frame']['cooperation_mission']['search']=search_proof
                    if search_audit.discovery and not proposal and not faults:public['frame']['cooperation_mission']['phase']='locking' if search_audit.lock is None else 'bidding'
                public['frame']['camera']=adapter.camera_metadata()
                if operator:
                    operator.annotate(public['actors'])
                if completed and not record:adapter.world.render() if hasattr(adapter,'world') else None;record=True
                metadata={'frame':frame,'sim_time':timestamp,'agents':public['frame']['agents'],'actions':public['frame']['actions'],'objects':public['frame']['objects'],
                          'camera':adapter.camera_metadata(),'cooperation_mission':public['frame']['cooperation_mission'],'search_mission':public['frame'].get('search_mission'),'public_state':copy.deepcopy(public)}
                recorder.write(adapter.rgb(),metadata,{adapter.observer_actor:adapter.observer_rgb()})
                public['recorded_image']=f'frames/{frame:06d}.jpg';public['recorded_cameras']={adapter.observer_actor:f'frames/{adapter.observer_actor}_{frame:06d}.jpg'};atomic_json(out/'public_snapshot.json',public)
                if search_audit and search_audit.discovery and discovery_evidence is None:
                    from PIL import Image
                    image=out/'discovery_native_rgb.jpg';Image.fromarray(adapter.observer_rgb()).save(image,quality=95)
                    discovery_evidence={'path':str(image.resolve()),'sha256':hashlib.sha256(image.read_bytes()).hexdigest(),'observer':adapter.observer_actor,'sim_time':timestamp,'generated':not adapter.native_physics}
                    log.write(event='wide_search_discovery_rgb',**discovery_evidence)
                if metrics['enclosed'] and not any(e['epoch']==metrics['proposal']['epoch'] for e in evidence):
                    image=out/f'tracker_evidence_epoch_{metrics["proposal"]["epoch"]}.jpg'
                    from PIL import Image
                    Image.fromarray(adapter.observer_rgb()).save(image,quality=95)
                    proof={'path':str(image.resolve()),'sha256':hashlib.sha256(image.read_bytes()).hexdigest(),'epoch':metrics['proposal']['epoch'],'tracker':adapter.observer_actor,'sim_time':timestamp,'generated':not adapter.native_physics}
                    evidence.append(proof);log.write(event='cooperation_native_evidence',sim_time=timestamp,**{k:v for k,v in proof.items() if k!='sim_time'})
            if record and frame%300==0:print('JOINT_PROGRESS',json.dumps({'sim_time':timestamp,'phase':public['frame']['cooperation_mission']['phase'],'decisions':decisions,'hold':metrics['hold_seconds'],'error':metrics.get('formation_error_max'),'fault':faults,'tracker_changed':tracker_changed,'searched':len(search_audit.visited) if search_audit else None}),flush=True)
            if completed:
                log.write(event='cooperation_mission_completed',sim_time=timestamp,metrics=metrics);break
            if (maintenance and maintenance.error) or (vision and vision.error):
                break
            if resumed_at is None and not (patrol_only and continuous_patrol) and time.monotonic()-started>cfg.get('wall_time_budget_seconds',2400.):raise TimeoutError('joint-task wall time exhausted')
            if mode=='mock' and frame%30==0:time.sleep(0)
        environment.operator_command = None
        for a in fleet:adapter.stop(a)
        stopped = environment.stop_requested or environment.mission_stop.is_set()
        viewer_retained = bool(stopped and not environment.stop_requested and keep_viewer and session is not None and patrol_only)
        # Drain inference without advancing physics or altering the accepted result.
        inference_drained=True
        for a,future in list(pending.items()):
            if stopped and not future.done():
                inference_drained=future.cancel() and inference_drained
                continue
            try:future.result(timeout=120);drivers[a].feedback({'status':'canceled','reason':'simulation ended'})
            except Exception:pass
        pending.clear();receipts=[{'actor':a,'receipt':r} for a,x in actors.items() for r in x.receipts]
        expected = list(fleet)
        if maintenance and (not vision or vision.report):
            expected.extend(MAINTENANCE_ACTORS)
            if maintenance.ready:
                receipts.extend({'actor': msg['sender'], 'receipt': msg['receipt']}
                                for actor in MAINTENANCE_ACTORS for msg in maintenance.agents.outbox[actor])
        model_verified=mode=='live' and all(any(r['actor']==a and r['receipt'].get('mode')=='live' for r in receipts) for a in expected)
        if viewer_retained:
            # Model-only tasks have no physics access. Calls already sent to the provider
            # may finish, while queued calls and retries are canceled for this mission.
            pool.shutdown(wait=False,cancel_futures=True)
            environment.ready_to_restart=True
        if patrol_only:
            last_views={a:actor.snapshot() for a,actor in actors.items()}
        result={'completed':completed,'stopped_by_user':stopped,'mode':mode,'native_physics':bool(adapter.native_physics),'model_live_verified':model_verified,'inference_drained':inference_drained,'viewer_retained':viewer_retained,
                'sim_time':(last_frame+1)/30,'wall_time':time.monotonic()-started,'agent_decision_failures':errors,
                'cooperation':{'metrics':last_metrics,'fault':faults,'pause_observed':bool(pause_observed),'tracker_changed':bool(tracker_changed),'actors':last_views,'evidence':evidence},
                'model_action_receipts':receipts,'model_decisions':{a:d.decisions for a,d in drivers.items()},'surface_guard':copy.deepcopy(adapter.surface_audit),
                'peer_guard':copy.deepcopy(adapter.peer_audit),'target_audit':copy.deepcopy(adapter.target_audit),
                'communication':{'maximum_fanout':router.maximum_fanout,'deliveries':router.deliveries,'drops':router.drops,'mode':'simulated bounded XY neighbors'},
                'limitations':['simulated semantic detection, not VLM','geometric dynamic containment, not grasping or a sealed fence','absolute scene scale remains unverified']}
        if search_audit:result['search_mission']=dict(search_audit.snapshot(),discovery_evidence=discovery_evidence)
        if observation_coverage:
            result['search_mission']['observation_coverage'] = observation_coverage.snapshot()
        if patrol_only:
            result['continuous_patrol']=dict(enabled=continuous_patrol,resumed_at=None)
            if patrol_progress:result['paired_patrol']=patrol_progress
            result['limitations']=['coverage counts confirmed sector arrivals','absolute scene scale remains unverified']
        if maintenance:result['maintenance']=maintenance.snapshot()
        if vision:
            result['vision'] = vision.snapshot()
            result['continuous_patrol'] = dict(enabled=continuous_patrol, resumed_at=resumed_at)
            if patrol_progress:result['paired_patrol']=patrol_progress
            result['limitations'] = [f'controlled graspable lane item in {cfg["scene_id"]}',
                                     'absolute scene scale remains unverified']
            result['model_live_verified'] = model_verified and vision.passed
        atomic_json(out/'summary.json',result);print('JOINT_SUMMARY',json.dumps({k:result[k] for k in ('completed','mode','native_physics','model_live_verified','sim_time','wall_time')}),flush=True)
        if keep_viewer and not environment.stop_requested:
            environment.ready_to_restart=True
            while not environment.stop_requested and environment.restart_requested is None:
                environment.process_requests(idle_wait=.02)
            if session is not None:session['next_job']=environment.restart_requested
        return result
    except BaseException as error:
        atomic_json(out/'failure.json',{'type':type(error).__name__,'error':str(error)});raise
    finally:
        pool.shutdown(wait=not viewer_retained,cancel_futures=True)
        if environment:environment.close()
        if maintenance:
            maintenance.close()
            adapter.patrol_maintenance = None
        if vision:
            vision.close()
        recorder.close();log.close()
        if adapter and not keep_viewer:adapter.close()
