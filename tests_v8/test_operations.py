import json
from pathlib import Path
import tempfile
import unittest
from unittest.mock import patch
import numpy as np
from scipy import ndimage
from closed_loop_v8.telemetry import JsonlCache,communications
from closed_loop_v8.sensors import lidar_scan
from closed_loop_v8.patrol import PatrolProgress,spread_cells,paired_spawn_cells,plan_patrol
from closed_loop_v8.scene_automation import SurfaceMap,NavigationError


class TestOperations(unittest.TestCase):
    def test_long_distance_flight_brakes_above_speed_limit(self):
        from closed_loop_v8.controllers import FlightController
        control=FlightController(.0282,max_speed=1.2)
        _,at_rest=control.command([0,0,3],[1,0,0,0],[0,0,0],[0,0,0],[50,0,3])
        _,overspeed=control.command([0,0,3],[1,0,0,0],[6,0,0],[0,0,0],[50,0,3])
        self.assertLess(at_rest[1]*overspeed[1],0)
        with self.assertRaises(ValueError):FlightController(.0282,max_speed=0)
    def test_incremental_log_waits_for_complete_line_and_handles_truncation(self):
        with tempfile.TemporaryDirectory() as root:
            path=Path(root)/'events.jsonl';cache=JsonlCache();path.write_bytes(b'{"n":1}\n{"n":')
            self.assertEqual(cache.read(path),[{'n':1}])
            with path.open('ab') as out:out.write(b'2}\n')
            self.assertEqual(cache.read(path),[{'n':1},{'n':2}]);self.assertEqual(len(cache.read(path)),2)
            path.write_bytes(b'{"n":0}\n');self.assertEqual(cache.read(path),[{'n':0}])

    def test_message_stream_filters_time_and_robot_without_inventing_text(self):
        events=[{'event':'a2a_neighbor_message','sim_time':t,'source':'G1','destination':actor,'message':'真实共享'} for t,actor in ((1,'G2'),(3,'U1'))]
        self.assertEqual(len(communications(events,2)),1)
        self.assertEqual(communications(events,2,actor='U1'),[])
        self.assertEqual(communications(events,4,actor='U1')[0]['text'],'真实共享')

    def test_lidar_reports_misses_and_actual_query_ranges(self):
        state={'id':'G4','kind':'ground','position':[1,2,3],'orientation':[1,0,0,0]};origins=[]
        def raycast(origin,direction,distance):
            origins.append(origin)
            return {'hit':True,'distance':2.,'collision':'/World/Collision/SceneObstacles'} if direction[0]>.8 else {'hit':False}
        result=lidar_scan(state,raycast,4.,beams=36)
        self.assertGreater(result['valid_hits'],0);self.assertIn(None,result['ranges_m'])
        self.assertEqual(result['actor'],'G4');self.assertAlmostEqual(origins[0][2],3.46)
        self.assertTrue(all(v in (None,2.) for v in result['ranges_m']))

    def test_message_stream_reads_actual_a2a_wire_payload(self):
        envelope={'event':'a2a_neighbor_message','sim_time':1,'source':'G2','destination':'G1',
            'parts':[{'mediaType':'application/json','data':{'message':'G2开始巡检分配区域'}}]}
        self.assertEqual(communications([envelope],1)[0]['text'],'G2开始巡检分配区域')
        envelope['parts'][0]['data']={'objects':[{'id':'P1','status':'verified'}]}
        self.assertEqual(communications([envelope],1)[0]['text'],'共享目标：P1（verified）')

    def test_distributed_spawns_include_disconnected_supported_regions(self):
        mask=np.zeros((40,20),bool);mask[2:12,2:18]=True;mask[28:38,2:18]=True
        cells=spread_cells(mask,[0,0],1.,2)
        self.assertGreater(abs(cells[0,0]-cells[1,0]),15)
        self.assertTrue(all(mask[tuple(c)] for c in cells))

    def test_pairs_span_remote_supported_regions_without_using_unknown_ground(self):
        safe=np.zeros((150,150),bool)
        for x,y in ((5,5),(5,130),(130,5),(130,130),(65,65)):safe[x:x+12,y:y+12]=True
        cells,tracking=paired_spawn_cells(np.zeros(safe.shape),safe,safe,[0,0],1.,pairs=5)
        labels,_=ndimage.label(safe)
        self.assertEqual(len(set(labels[tuple(c)] for c in cells)),5)
        self.assertTrue(np.all(np.ptp(cells,axis=0)>100))
        self.assertTrue(all(tracking[tuple(c)] and safe[tuple(c)] for c in cells))
        with self.assertRaises(ValueError):paired_spawn_cells(np.zeros(safe.shape),safe,np.zeros_like(safe),[0,0],1.)

    def test_ground_routes_can_be_reused_by_a_paired_aircraft(self):
        mask=np.zeros((30,30),bool);mask[2:28,2:28]=True
        starts={'G1':[15.,15.,.29]}
        routes,_,_,masks=plan_patrol(starts,np.zeros(mask.shape),mask,mask,np.zeros(mask.shape),[0,0],1.,max_points=3)
        self.assertEqual(len(routes['G1']),3)
        self.assertTrue(all(masks['G1'][tuple(map(int,p))] for p in routes['G1']))

    def test_real_agent_tasks_name_the_paired_robot(self):
        from closed_loop_v8.presentation import build_tasks
        cfg={'starts':{'G1':[0,0,0],'U1':[0,0,3]},'sectors':{'G1':[1,0],'U1':[1,0,3]},
             'teams':[{'id':'T1','ground':'G1','aerial':'U1'}]}
        tasks=build_tasks(cfg)
        self.assertEqual(tasks['G1']['partner'],'U1');self.assertEqual(tasks['U1']['partner'],'G1')
        self.assertEqual(tasks['U1']['team_id'],'T1');self.assertIn('空地协作组',tasks['G1']['instruction'])

    def test_patrol_progress_requires_physical_arrival_including_altitude(self):
        cfg={'starts':{'G1':[0,0,0],'U1':[0,0,2]},'sectors':{'G1':[1,0],'U1':[1,0,5]},'patrol_routes':{'G1':[[1,0],[2,0]],'U1':[[1,0,5]]}}
        tracker=PatrolProgress(cfg)
        tracker.update({'G1':{'position':[1,0,0],'kind':'ground'},'U1':{'position':[1,0,2],'kind':'aerial'}})
        self.assertEqual(tracker.indices,{'G1':1,'U1':0});self.assertFalse(tracker.snapshot()['complete'])

    def test_explicit_rule_mode_does_not_stop_before_patrol_arrival(self):
        from closed_loop_v8.agent import RobotAgent
        actor=RobotAgent('G1',mode='rule_fallback')
        observation={'self':{'id':'G1','kind':'ground','position':[.6,0,0]},'sector':[1,0],
            'patrol':{'complete':False},'objects':[],'messages':[]}
        call=actor.decide(observation)[0]
        self.assertEqual(call['function']['name'],'navigate')
        self.assertEqual(json.loads(call['function']['arguments']),{'target':[1,0]})

    def test_patrol_corridor_cannot_be_bypassed(self):
        nav=SurfaceMap(np.zeros((6,6)),np.ones((6,6),bool),[0,0],1.)
        nav.patrol_masks={'G1':np.indices((6,6))[0]<3}
        with self.assertRaises(NavigationError):nav.plan([1,1],[4,4],actor='G1')

    def test_warm_start_reuses_process_and_requires_registered_scene(self):
        from closed_loop_v8.console import RunController
        class Process:
            def poll(self):return None
        class Reply:
            def __enter__(self):return self
            def __exit__(self,*args):pass
            def read(self):return b'{"accepted":true}'
        calls=[]
        with tempfile.TemporaryDirectory() as root:
            root=Path(root);config=root/'scene.json';config.write_text('{}');index=root/'index.json';index.write_text(json.dumps({'scene_config':str(config)}))
            controller=RunController(root,index,root/'private.json',process_factory=lambda *a,**k:(calls.append(a) or Process()))
            controller.start('第一次巡检');recording=controller.current/'recording';recording.mkdir();(recording/'summary.json').write_text('{"completed":false}')
            with patch('closed_loop_v8.console.urlopen',return_value=Reply()) as request:
                result=controller.start('第二次巡检',duration=20)
            self.assertTrue(result['warm']);self.assertEqual(len(calls),1)
            body=json.loads(request.call_args.args[0].data);self.assertEqual(body['seconds'],20)
            with self.assertRaises(ValueError):controller.start('任务',scene_id='../../secret')
            with self.assertRaises(ValueError):controller.start('任务',duration=float('nan'))
            controller.log_handle.close()
