import copy,hashlib,json,tempfile,unittest
from pathlib import Path
from closed_loop_v8.skills import SkillGateway
from closed_loop_v8.incident import IncidentMission,mission_duration_allowed


class Physics:
    def __init__(self):
        self.positions={'U1':[0.,0.,50.],'G1':[10.,0.,.25],'G2':[0.,0.,.25]};self.visible=set();self.evidence=None;self.authorized=[];self.states=[]
    def state(self,a):return {'id':a,'kind':'aerial' if a.startswith('U') else 'ground','position':self.positions[a][:],'velocity':[0.,0.,0.]}
    def move(self,a,target):pass
    def stop(self,a):pass
    def set_incident_state(self,state):self.states.append(state)
    def incident_visible(self,a,obj):return a in self.visible
    def response_candidate(self,a,obj):return {'actor':a,'approach_position':[1.6,0.],'path_length_m':abs(self.positions[a][0]-1.6)} if a.startswith('G') else None
    def authorize_incident_response(self,a,target):self.authorized.append((a,target))
    def inspection_evidence(self,a,obj):return self.evidence


class Log:
    def __init__(self):self.events=[]
    def write(self,**event):self.events.append(event)


class TestIncidentMission(unittest.TestCase):
    def test_incident_tools_are_opt_in_for_existing_scenarios(self):
        from closed_loop_v8.agent import tools_for_kind
        old={t['function']['name'] for t in tools_for_kind('ground')}
        self.assertNotIn('assign_response',old);self.assertNotIn('isolate',old)
        new={t['function']['name'] for t in tools_for_kind('ground',incident=True)}
        self.assertIn('assign_response',new);self.assertIn('isolate',new)
    def setUp(self):
        self.p=Physics();self.g=SkillGateway(self.p,{},bounds=[-100,100,-100,100],operation_range=1.8,altitude_range=(.1,100))
        self.tasks={a:{'mission':'巡检全场景，发现异常后协作处置','instruction':'巡检分配区域','waypoint':[3.,0.]} for a in self.p.positions};self.log=Log()
        self.m=IncidentMission({'incident':{'id':'A1','position':[0.,0.,.4],'activate_at':20.,'classification':'违规堆放设备箱'},'completion_coverage_fraction':.999},self.p,self.g,self.tasks,self.log)
    def at(self,t):self.g.now=t;self.m.tick(t)
    def detect(self):self.at(20);self.p.visible.add('U1');return self.m.observe('U1')

    def test_hidden_event_is_not_a_preloaded_agent_target(self):
        self.p.visible.add('U1');self.at(19.9)
        self.assertEqual(self.m.observe('U1'),[]);self.assertNotIn('A1',str(self.tasks))
        self.at(20);self.p.visible.clear();self.assertEqual(self.m.observe('U1'),[])
        self.p.visible.add('U1');observed=self.m.observe('U1')[0]
        self.assertEqual(observed['observation_source'],'camera_frustum_physx_semantic')
        self.assertEqual(self.m.snapshot()['incident']['detected_by'],'U1')

    def test_assignment_is_model_requested_and_uses_reachable_candidates(self):
        with self.assertRaisesRegex(ValueError,'not_observed'):self.m.assign('U1','A1','G2')
        observed=self.detect()[0];self.assertEqual(len(observed['candidate_responders']),2)
        with self.assertRaises(ValueError):self.m.assign('U1','A1','U1')
        result=self.m.assign('U1','A1','G2')
        self.assertEqual(result['assigned_actor'],'G2');self.assertEqual(self.p.authorized[0][0],'G2')
        self.assertEqual(self.g.epochs['G2'],2);self.assertIn('A1',str(self.tasks['G2']))
        with self.assertRaisesRegex(ValueError,'already_assigned'):self.m.assign('U1','A1','G1')

    def test_report_provenance_and_evidence_gate_prevent_magic_completion(self):
        self.detect();self.m.assign('U1','A1','G2');self.assertEqual(self.m.reported('G2'),[])
        self.m.receive_report('G2','U1',[copy.deepcopy(self.g.objects['A1'])])
        self.assertEqual(self.m.reported('G2')[0]['observation_source'],'a2a_report')
        self.assertFalse(self.m.verify('G2','A1'));self.assertNotEqual(self.g.objects['A1']['status'],'verified')
        with self.assertRaisesRegex(ValueError,'verification_required'):self.m.contain('G2','A1')
        self.p.positions['G2']=[1.6,0,.25];self.p.evidence={'rgb_path':'evidence/A1.jpg','ray_hit_path':'/World/Incidents/A1'}
        self.assertTrue(self.m.verify('G2','A1'));self.m.contain('G2','A1')
        self.assertEqual(self.g.objects['A1']['status'],'contained')
        self.assertIn('等待人工',self.m.snapshot()['incident']['resolution'])
        self.assertNotIn('completed',[x['phase'] for x in self.m.snapshot()['timeline']])

    def test_complete_requires_coverage_and_anomaly_loop(self):
        progress={'complete':True,'coverage':{'ground':{'fraction':1.},'aerial':{'fraction':1.}}}
        self.assertFalse(self.m.ready_to_complete(progress))
        self.detect();self.m.assign('U1','A1','G2');self.p.positions['G2']=[1.6,0,.25];self.p.evidence={'rgb_path':'evidence/A1.jpg'}
        self.m.verify('G2','A1');self.m.contain('G2','A1')
        self.m.on_navigation('G2',{'owner':'G2','mode':'live','response_id':'test-receipt'})
        progress['coverage']['aerial']['fraction']=.8;self.assertFalse(self.m.ready_to_complete(progress))
        progress['coverage']['aerial']['fraction']=1.;self.assertTrue(self.m.ready_to_complete(progress))
        self.m.mark_complete();self.assertEqual(self.m.snapshot()['phase'],'completed')
        self.assertEqual(self.m.snapshot()['timeline'][-1]['event'],'incident_mission_completed')

    def test_long_prepared_mission_duration_has_a_validated_configured_bound(self):
        self.assertTrue(mission_duration_allowed(1200,{'mission_seconds':1500}))
        for value in (True,float('nan'),1501,4):self.assertFalse(mission_duration_allowed(value,{'mission_seconds':1500}))
        self.assertFalse(mission_duration_allowed(1200,{}))

    def test_actual_tool_boundary_dispatches_then_inspects_then_isolates(self):
        from closed_loop_v8.agent import validate_tool_call
        self.detect()
        skill,args=validate_tool_call({'id':'dispatch1','type':'function','function':{'name':'assign_response','arguments':'{"object_id":"A1","responder":"G2"}'}})
        result=self.g.submit('U1',{'agent_id':'U1','action_id':'dispatch1','epoch':self.g.epochs['U1'],'skill':skill,'args':args})
        self.assertEqual(result['status'],'succeeded');self.assertEqual(result['assigned_actor'],'G2')
        epoch=self.g.epochs['G2'];self.p.positions['G2']=[1.6,0,.25];self.p.evidence={'rgb_path':'evidence/A1.jpg'}
        verification=self.g.submit('G2',{'agent_id':'G2','action_id':'verify1','epoch':epoch,'skill':'verify','args':{'object_id':'A1'}})
        self.assertEqual(verification['status'],'running');self.g.update(21.3)
        self.assertEqual(self.g.objects['A1']['status'],'verified')
        self.g.submit('G2',{'agent_id':'G2','action_id':'isolate1','epoch':epoch,'skill':'isolate','args':{'object_id':'A1'}});self.g.update(22.6)
        self.assertEqual(self.g.objects['A1']['status'],'contained')

    def test_report_and_dispatch_traverse_explicit_mission_bus(self):
        from closed_loop_v8.isaac_environment import IsaacEnvironment
        self.p.positions['G2']=[80.,0.,.25]
        env=IsaacEnvironment(self.g,{'ground':1.6,'aerial':6.},mission_policy={'communication_range_m':200.,'communication_channel':'mission_bus'})
        self.assertEqual(env.sense('U1')['objects'],[]);self.detect()
        deliveries=env.broadcast('U1',{'objects':self.m.observe('U1')},'detected1',self.g.epochs['U1'])['delivered']
        self.assertIn('G2',[d['destination'] for d in deliveries]);self.assertEqual(env.sense('G2')['objects'][0]['observation_source'],'a2a_report')
        result=env.rpc('U1','tools/call',{'name':'assign_response','arguments':{'object_id':'A1','responder':'G2','epoch':self.g.epochs['U1']}})['structuredContent']
        self.assertEqual(result['status'],'succeeded');self.assertTrue(result['delivered'])
        self.assertEqual(env.sense('G2')['objects'][0]['assigned_actor'],'G2')

    def test_video_export_cannot_turn_incomplete_or_mock_run_into_completed_demo(self):
        from tools_v8.export_incident_demo import export
        for complete,mode in ((False,'live'),(True,'mock')):
            with tempfile.TemporaryDirectory() as folder:
                root=Path(folder);(root/'summary.json').write_text(json.dumps({'completed':complete,'mode':mode}))
                (root/'manifest.json').write_text('{}');target=root/'film.mp4'
                with self.assertRaisesRegex(ValueError,'full live mission'):export(root,target)
                self.assertFalse(target.exists())

    def completion_fixture(self,root):
        # Synthetic verifier fixture only, never an actual live-run acceptance.
        actors=[p+str(i) for i in range(1,6) for p in ('G','U')]
        rgb=root/'unit_fixture.jpg';rgb.write_bytes(b'UNIT_TEST_NOT_NATIVE_RGB')
        receipt=lambda a:{'owner':a,'response_id':'fixture-'+a,'mode':'live'}
        evidence={'rgb_path':str(rgb),'rgb_sha256':hashlib.sha256(rgb.read_bytes()).hexdigest(),'generative_repair_applied':False,'rendered_alert_roi_red_fraction':.2,'ray_hit_path':'/World/Incidents/A1'}
        names=['incident_injected','incident_detected','incident_report_delivered','incident_assigned','incident_verified','incident_contained','patrol_resumed','incident_mission_completed','mission_completed']
        events=[{'event':name,'phase':'completed'} for name in names]
        events += [{'event':'model_response','owner':a,'response_id':'fixture-'+a,'mode':'live','status':'success'} for a in actors]
        events.append({'event':'skill_requested','skill':'assign_response','result':{'status':'succeeded'},'model_receipt':receipt('U1')})
        summary={'completed':True,'mode':'live','model_live_verified':True,'inference_drained':True,'sim_time':100,'wall_time':100,
          'live_evidence':{'agents_with_action_receipts':actors,'action_receipts':{a:receipt(a) for a in actors}},
          'patrol':{'complete':True,'coverage':{'ground':{'fraction':1},'aerial':{'fraction':1}}},
          'incident_mission':{'phase':'surveying','incident':{'id':'A1','status':'contained','detected_by':'U1','assigned_actor':'G1','resolution':'UNIT_TEST'},'timeline':[{'event':'incident_mission_completed','phase':'completed'}]},
          'actions':[{'skill':s,'status':'succeeded','args':{'object_id':'A1'}} for s in ('verify','isolate')],
          'objects':{'A1':{'evidence':evidence}},'surface_guard':{'violations':0,'gaussian_body_violations':0}}
        (root/'manifest.json').write_text(json.dumps({'robots':actors}))
        (root/'summary.json').write_text(json.dumps(summary));(root/'events.jsonl').write_text('\n'.join(map(json.dumps,events)))
        return summary,events

    def test_legacy_phase_display_does_not_override_both_original_completion_logs(self):
        from tools_v8.verify_incident_run import verify
        with tempfile.TemporaryDirectory() as folder:
            root=Path(folder);self.completion_fixture(root)
            self.assertTrue(verify(root)['passed'])

    def test_completed_display_cannot_replace_missing_original_completion_events(self):
        from tools_v8.verify_incident_run import verify
        with tempfile.TemporaryDirectory() as folder:
            root=Path(folder);summary,events=self.completion_fixture(root);summary['incident_mission']['phase']='completed'
            (root/'summary.json').write_text(json.dumps(summary))
            (root/'events.jsonl').write_text('\n'.join(json.dumps(e) for e in events if e['event']!='incident_mission_completed'))
            with self.assertRaisesRegex(ValueError,'lifecycle event'):verify(root)
            (root/'events.jsonl').write_text('\n'.join(map(json.dumps,events)))
            summary['incident_mission']['timeline']=[];(root/'summary.json').write_text(json.dumps(summary))
            with self.assertRaisesRegex(ValueError,'timeline state'):verify(root)

    def test_initial_agent_tasks_have_no_incident_id_or_location(self):
        from closed_loop_v8.presentation import build_tasks
        cfg={'starts':{'G1':[0,0,.25],'U1':[0,0,50]},'sectors':{'G1':[3,2],'U1':[3,2,50]},'incident':{'id':'A1','position':[987.6,654.3,1.]}}
        tasks=build_tasks(cfg,'巡检全场并协作处理异常');text=json.dumps(tasks,ensure_ascii=False)
        self.assertNotIn('987.6',text);self.assertNotIn('A1',text)

    def test_retasked_robot_timeline_does_not_leak_future_assignment(self):
        from closed_loop_v8.presentation import ControlTimeline
        original={'instruction':'巡检','waypoint':[0,0]};replacement={'instruction':'复核A1','waypoint':[5,5]}
        events=[{'event':'task_received','agent_id':'G1','sim_time':0,'task':original},
                {'event':'task_reassigned','agent_id':'G1','sim_time':20,'task':replacement}]
        timeline=ControlTimeline(['G1'],events)
        self.assertEqual(timeline.at(19)['G1']['task'],original);self.assertEqual(timeline.at(20)['G1']['task'],replacement)

    def test_waypoint_arrival_can_record_a_pose_inside_normal_sampling_stride(self):
        import numpy as np
        from closed_loop_v8.coverage import CoverageProgress
        with tempfile.TemporaryDirectory() as folder:
            path=Path(folder)/'nav.npz';mask=np.ones((10,10),bool)
            np.savez(path,coverage_ground_mask=mask,coverage_aerial_mask=mask,coverage_aerial_radius=np.ones(mask.shape),origin=[0,0],step=1.)
            tracker=CoverageProgress({'coverage_grid':str(path),'coverage_ground_radius':1.})
            tracker.update({'G1':{'position':[2.,2.,0.],'kind':'ground'}});count=tracker.snapshot()['ground']['covered_cells']
            near={'G1':{'position':[2.3,2.3,0.],'kind':'ground'}};tracker.update(near)
            self.assertEqual(tracker.snapshot()['ground']['covered_cells'],count)
            tracker.update(near,force=True);self.assertGreater(tracker.snapshot()['ground']['covered_cells'],count)
