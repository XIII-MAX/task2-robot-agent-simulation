from concurrent.futures import CancelledError, Future
from io import BytesIO
import json
from pathlib import Path
from tempfile import TemporaryDirectory
from threading import Event
from types import SimpleNamespace
import unittest
from unittest.mock import Mock, patch

import numpy as np

from closed_loop_v8.console import RunController
from closed_loop_v8.cooperation_models import CooperativeModel
from closed_loop_v8.exploration import SearchState
from closed_loop_v8.models import AgentModel, ModelProfile
from closed_loop_v8.patrol_maintenance import CONTINUE_PATROL, PATROL_CHECKPOINTS, PatrolMaintenance


class ContinuousPatrolTest(unittest.TestCase):
    def test_task_stop_retains_worker_and_next_start_reuses_it(self):
        with TemporaryDirectory() as directory:
            root = Path(directory)
            config = root/'scene.json'
            scenario = {'cooperation':{'patrol_only':True}}
            config.write_text(json.dumps(scenario))
            index = root/'index.json'
            index.write_text(json.dumps({'scene_config':str(config)}))
            process = Mock()
            process.poll.return_value = None
            spawn = Mock(return_value=process)
            controller = RunController(root,index,root/'private.json',process_factory=spawn)
            controller.start('首次巡检')
            recording = controller.current/'recording'
            (recording/'frames').mkdir(parents=True)
            (recording/'frames/000000.jpg').touch()
            (recording/'manifest.json').write_text(json.dumps({'scene':scenario}))

            def worker(request, timeout):
                if request.full_url.endswith('/stop-mission'):
                    (recording/'summary.json').write_text(json.dumps(dict(
                        stopped_by_user=True, viewer_retained=True, inference_drained=False)))
                return BytesIO(b'{"accepted":true}')

            try:
                with patch('closed_loop_v8.console.urlopen', side_effect=worker) as request:
                    self.assertEqual(controller.stop(), {'stopping':True})
                    controller.stop_thread.join(2)
                    self.assertFalse(controller.stop_requested)
                    self.assertEqual(controller.state()['phase'], 'stopped')
                    next_run = controller.start('重新巡检')
                self.assertEqual([call.args[0].full_url.rsplit('/',1)[1] for call in request.call_args_list],
                                 ['stop-mission','mission'])
                self.assertTrue(next_run['warm'])
                self.assertIn(recording.parent.name, controller.state()['startup_preview'])
                process.terminate.assert_not_called()
                spawn.assert_called_once()
            finally:
                controller.log_handle.close()

    def test_canceled_model_task_cannot_start_an_http_request(self):
        model = AgentModel('G1',Mock(),ModelProfile('deepseek','live','test',api_key='unit-test'))
        model.cancel_requested = Event()
        model.cancel_requested.set()
        with patch('urllib.request.urlopen') as request, self.assertRaises(CancelledError):
            model.turn([])
        request.assert_not_called()

    def test_previous_model_calls_are_evicted_with_their_tool_feedback(self):
        model = CooperativeModel('U1', {'U1':'aerial'}, None, Mock(), 'mock', history_turns=2)
        model.mode = 'live'
        model.client = Mock(last_receipt={'owner':'U1', 'mode':'live'})
        request = {'tool':'begin_search', 'observation':{}}
        for turn in range(4):
            model.client.turn.return_value = {
                'role':'assistant', 'tool_calls':[{'id':str(turn),
                'function':{'name':'begin_search', 'arguments':'{}'}}],
            }
            model.decide(request,turn)
            model.feedback({'status':'accepted'})
        self.assertEqual([message['role'] for message in model.messages],
                         ['system','user','assistant','tool','user','assistant','tool'])
        self.assertEqual([message['tool_call_id'] for message in model.messages if message['role']=='tool'], ['2','3'])

    def test_console_default_is_continuous_only_for_visual_patrol(self):
        for config, seconds, expected in [
            ({'vision_maintenance': {'scout': 'G4'}}, None, True),
            ({'vision_maintenance': {'scout': 'G4'}}, 30, False),
            ({'cooperation': {'patrol_only': True}}, None, True),
            ({'cooperation': {'patrol_only': True}}, 30, False),
            ({}, None, False),
        ]:
            with self.subTest(config=config, seconds=seconds), TemporaryDirectory() as path:
                root = Path(path)
                scene = root / 'scene.json'
                scene.write_text(json.dumps(config))
                index = root / 'index.json'
                index.write_text(json.dumps({'scene_config': str(scene)}))
                spawn = Mock()
                controller = RunController(root, index, root/'private.json', process_factory=spawn)
                controller.start('覆盖厂区通道', duration=seconds)
                try:
                    self.assertEqual('--continuous-patrol' in spawn.call_args.args[0], expected)
                finally:
                    controller.log_handle.close()

    def test_ground_actor_only_claims_sectors_in_its_supported_territory(self):
        settings = {'sectors': [
            {'id':'G-1', 'kind':'ground', 'position':[8.,0.], 'eligible_actors':['G1']},
            {'id':'G-2', 'kind':'ground', 'position':[4.,0.], 'eligible_actors':['G2']},
        ]}
        actor = SearchState('G1','ground',{'G1':'ground','G2':'ground'},settings,Mock())
        actor.advance(0., {'position':[0.,0.,0.]})
        self.assertEqual([sector['id'] for sector in actor.candidates(0.)], ['G-1'])

    def test_released_scout_visits_new_sectors_before_revisiting(self):
        settings = {
            'reserved_scout': 'G4',
            'patrol_pairs': [{'id': 'P4', 'air': 'U4', 'ground': 'G4',
                              'air_sector': 'U-P4', 'ground_sector': 'G-P4'}],
            'sectors': [{'id': sid, 'kind': 'ground', 'position': [x, 0.]}
                        for sid, x in [('G-F1', 3.), ('G-F2', 8.)]],
        }
        search = SearchState('G4', 'ground', {'G4':'ground', 'U4':'aerial'}, settings, Mock())
        search.advance(12., {'position': [0., 0., 0.]})
        search.pair_arrival = {'sector_id':'G-P4'}
        search.visited.add('G-F1')
        self.assertEqual(search.candidates(12.), [])
        search.repeat_patrol = True
        self.assertEqual([sector['id'] for sector in search.candidates(12.)], ['G-F2'])
        search.visited.add('G-F2')
        search.last_visit.update({'G-F1':5., 'G-F2':11.})
        self.assertEqual(search.candidates(12.)[0]['id'], 'G-F1')

    def test_h1_requires_authorization_then_cycles_and_yields(self):
        patrol = PatrolMaintenance(SimpleNamespace(), 'mock', None, Mock())
        patrol.origin = np.zeros(3)
        exit_point = np.array([*PATROL_CHECKPOINTS[1], 1.])
        patrol._state = Mock(return_value=(exit_point, 1., None, None))
        patrol.pool = Mock()
        patrol.agents = Mock()
        authorization = Future()
        patrol.pool.submit.return_value = authorization
        patrol.advance_patrol(70., 2100, {})
        patrol.pool.submit.assert_not_called()
        patrol.phase = 'released'
        patrol.advance_patrol(71., 2130, {})
        self.assertEqual(patrol.patrol_phase, 'awaiting_agent')
        self.assertEqual(patrol.pool.submit.call_args.args[1], CONTINUE_PATROL)
        authorization.set_result(dict(sender='H1',recipient='G4',recipients=['G4'],
                                      action=CONTINUE_PATROL,message='接续巡检',receipt={'owner':'H1'}))
        patrol.advance_patrol(72., 2160, {})
        self.assertEqual(patrol.waypoint, PATROL_CHECKPOINTS[0])
        patrol.advance_patrol(73., 2190, {'G4': {'kind':'ground','position':[1.2, exit_point[1], 0.]}})
        self.assertEqual(patrol.patrol_phase, 'yielding')
        patrol._state.return_value = (np.array([*PATROL_CHECKPOINTS[0],1.]),1.,None,None)
        patrol.advance_patrol(84., 2520, {})
        self.assertEqual(patrol.patrol_visits,1)
        self.assertEqual(patrol.waypoint,PATROL_CHECKPOINTS[1])
        self.assertTrue(patrol.complete)

    def test_h1_safety_fault_does_not_revoke_successful_clearance(self):
        patrol = PatrolMaintenance(SimpleNamespace(), 'mock', None, Mock())
        patrol.phase, patrol.patrol_phase = 'released', 'patrolling'
        patrol._state = Mock(return_value=(np.array([0., 0., .25]), .4, None, None))
        patrol.advance_patrol(90., 2700, {})
        self.assertTrue(patrol.complete)
        self.assertEqual(patrol.patrol_phase, 'failed')
        self.assertIn('upright support', patrol.patrol_error)

    def test_h1_turns_to_face_the_previous_checkpoint_before_walking(self):
        patrol = PatrolMaintenance(SimpleNamespace(), 'mock', None, Mock())
        patrol.ready = True
        patrol.phase, patrol.patrol_phase = 'released', 'patrolling'
        patrol.origin = np.zeros(3)
        patrol.waypoint = PATROL_CHECKPOINTS[0]
        patrol.humanoid = Mock()
        position = np.array([*PATROL_CHECKPOINTS[1], 1.])
        pose = patrol.humanoid.robot.get_world_pose

        pose.return_value = position, np.array([1., 0., 0., 0.])
        patrol.control(.01)
        forward, sideways, turn = patrol.humanoid.forward.call_args.args[1]
        self.assertEqual((forward, sideways), (0., 0.))
        self.assertGreater(abs(turn), .5)

        pose.return_value = position, np.array([0., 0., 0., 1.])
        patrol.control(.01)
        forward, sideways, turn = patrol.humanoid.forward.call_args.args[1]
        self.assertGreater(forward, 0.)
        self.assertEqual(sideways, 0.)
        self.assertAlmostEqual(turn, 0.)
