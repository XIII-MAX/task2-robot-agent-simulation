import unittest
from pathlib import Path
from tempfile import TemporaryDirectory
from types import SimpleNamespace
from unittest.mock import Mock, patch

import numpy as np

from closed_loop_v8.maintenance import DROP, MaintenanceAgents, placement_verified
from closed_loop_v8.maintenance_console import MaintenanceConsole
from closed_loop_v8.maintenance_site import select_site
from closed_loop_v8.scene_automation import SurfaceMap
from tools_v8.run_joint_factory import joint_agents, lead_route_clearance
from tools_v8.run_maintenance_live import MaintenanceCell


class Log:
    def __init__(self):
        self.events = []

    def write(self, **event):
        self.events.append(event)


class TestMaintenance(unittest.TestCase):
    def test_joint_mission_keeps_separate_owners_and_delivers_passage_evidence(self):
        agents = joint_agents('preflight', None, Log())
        self.assertEqual(len(agents.outbox), 12)
        passage = agents.decide('report_passage', {'exit_line_x_m': 1.38}, 150)
        agents.mode = 'live'
        client = Mock(last_receipt={'response_id': 'test-ground'})
        client.decide.return_value = {'action': 'join_northeast_team', 'message': '接受'}
        agents.clients['G2'] = client
        response = agents.decide('join_northeast_team', {'goal': [2.5, -1.5]}, 150)
        self.assertEqual(client.decide.call_args.args[2]['received'], [passage])
        self.assertEqual(response['sender'], 'G2')
        self.assertEqual(passage['recipients'], ['G1', 'G2', 'G3'])
        self.assertNotIn('U2', passage['recipients'])

    def test_h1_release_uses_the_complete_driving_path(self):
        self.assertLess(lead_route_clearance((.10, -.62, .9)), .1)
        self.assertGreater(lead_route_clearance((1.83, -.23, .9)), .74)

    def test_factory_site_avoids_unverified_and_sloping_road(self):
        height = np.zeros((60, 60))
        allowed = np.ones_like(height, dtype=bool)
        clear = allowed.copy()
        clear[32:34, :] = False
        height[48:, :] = np.arange(12)[:, None] * .02
        surface = SurfaceMap(height, allowed, [0, 0], 1., body_clear_safe=clear)
        anchor, relief = select_site(surface, [21., 25.])
        self.assertEqual(anchor.tolist(), [37., 25., 0.])
        self.assertAlmostEqual(relief, 0.)

    def test_h1_does_not_take_a_physics_step_when_its_agent_declines_the_patrol(self):
        cell = MaintenanceCell.__new__(MaintenanceCell)
        cell.state = Mock(return_value={'h1_upright': .99, 'h1_position_m': [-1.65, -.34, 1.05]})
        cell.record_frame = Mock()
        cell.set_phase = Mock()
        cell.frame = 0
        cell.recent = []
        cell.step = Mock()
        cell.agents = MaintenanceAgents('preflight', None, Log())
        cell.agents.mode = 'live'
        cell.agents.clients['H1'] = Mock(last_receipt={'response_id': 'test-wait-1'})
        cell.agents.clients['H1'].decide.return_value = {'action': 'wait', 'message': '等待'}
        with self.assertRaisesRegex(ValueError, 'H1 did not authorize begin_patrol'):
            cell.run()
        cell.step.assert_not_called()
        self.assertEqual(cell.agents.log.events, [])

    def test_only_lifted_settled_debris_in_drop_zone_qualifies(self):
        self.assertTrue(placement_verified(DROP, 0., .24))
        self.assertFalse(placement_verified(DROP, 0., .07))
        self.assertFalse(placement_verified(DROP, .2, .24))
        self.assertFalse(placement_verified((.5, -.34, DROP[2]), 0., .24))
        self.assertFalse(placement_verified((.5, .33, .08), 0., .24))

    def test_robot_model_receives_the_peer_message_and_can_withhold_action(self):
        agents = MaintenanceAgents('preflight', None, Log())
        report = agents.decide('report_obstruction', {'range_m': .8}, 121)
        agents.mode = 'live'
        with patch('closed_loop_v8.maintenance.AgentModel') as model:
            client = model.return_value
            client.last_receipt = {'response_id': 'test-1'}
            client.decide.return_value = {'action': 'wait', 'message': '等待'}
            agents.clients = {'M1': client}
            with self.assertRaisesRegex(ValueError, 'did not authorize'):
                agents.decide('remove_obstruction', {'gripper_available': True}, 121)
            self.assertEqual(client.decide.call_args.args[2]['received'], [report])
            self.assertEqual(agents.outbox['M1'], [])

    def test_console_limits_artifacts_and_closes_the_spawned_worker(self):
        with TemporaryDirectory() as name:
            project = Path(name)
            console = MaintenanceConsole(project, project / 'unused.json')
            self.assertEqual(console.state()['phase'], 'idle')
            with patch('closed_loop_v8.maintenance_console.subprocess.Popen') as spawn:
                worker = spawn.return_value
                worker.poll.return_value = None
                run = console.start()['run_id']
                self.assertEqual(console.state()['phase'], 'starting')
                with self.assertRaises(ValueError):
                    console.start()
                with self.assertRaises(ValueError):
                    console.image(run, '../events.jsonl')
                with self.assertRaises(ValueError):
                    console.run_path('../../outside')
                self.assertTrue(console.stop()['stopped'])
                worker.terminate.assert_called_once_with()
                worker.wait.assert_called_once()
            console.process = SimpleNamespace(poll=lambda: 0)
            self.assertEqual(console.state()['phase'], 'stopped')
