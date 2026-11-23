import unittest
from types import SimpleNamespace
from unittest.mock import Mock, patch

import numpy as np

from closed_loop_v8.cooperation import ContainmentJudge, formation_goal
from closed_loop_v8.patrol_maintenance import PatrolMaintenance, STAGING_SECONDS
from closed_loop_v8.road_navigation import supported_cruise_speed


class PatrolMaintenanceTest(unittest.TestCase):
    def test_only_an_authorized_patrol_sighting_can_deploy_once(self):
        mock_stage = Mock()
        mock_stage.GetPrimAtPath.return_value = None
        adapter = SimpleNamespace(stage=mock_stage, scenario={})
        work = PatrolMaintenance(adapter, 'mock', None, Mock())
        self.addCleanup(work.close)
        report = {'id': 'T1', 'observer': 'U1', 'ray_hit_path': '/World/Dynamic/T1'}
        with self.assertRaisesRegex(ValueError, 'native sighting'):
            work.deploy(report, {'owner': 'G1'}, {}, 12., 360)
        self.assertEqual(work.phase, 'standby')
        with patch('closed_loop_v8.patrol_maintenance.factory_site', return_value=(np.zeros(3), {})), \
             patch.object(work, '_mount') as mount, patch.object(work, '_mount_markings'):
            work.deploy(report, {'owner': 'U1'}, {}, 12., 360)
            work.deploy(report, {'owner': 'U1'}, {}, 12.5, 375)
            self.assertEqual(work.phase, 'dispatching')
            self.assertEqual(set(work.snapshot()['deployment_anchors']), {'H1','M1'})
            self.assertEqual(work.snapshot()['active_actors'], [])
            work.advance(12.5, 375)
            mount.assert_not_called()
            work.advance(12.+STAGING_SECONDS+.01, 450)
        mount.assert_called_once()
        self.assertEqual(work.dispatched_at, 12.)
        self.assertGreater(work.deployed_at, work.dispatched_at)
        self.assertEqual(work.agents.outbox['U1'][0]['recipients'], ['H1', 'M1'])
        self.assertFalse(work.complete)

    def test_ready_ground_team_cannot_bank_hold_before_h1_clearance(self):
        members = dict(tracker='U1', blocker_0='G1', blocker_1='G2', blocker_2='G3')
        proposal = {'id': 'C1', 'members': members}
        target = [0., 0.]
        poses = {actor: {'position': target if role == 'tracker' else formation_goal(target, role)}
                 for role, actor in members.items()}
        views = {actor: {'proposal': proposal, 'phase': 'running', 'tracker_age': 0.}
                 for actor in members.values()}
        judge = ContainmentJudge({'hold_seconds': 10., 'minimum_target_displacement': 0.})
        for now in (12., 24.):
            self.assertFalse(judge.update(now, poses, target, views, allow_hold=False)['enclosed'])
        self.assertEqual(judge.update(25., poses, target, views)['hold_seconds'], 0.)
        self.assertTrue(judge.update(35., poses, target, views)['complete'])

    def test_road_speed_preserves_flat_cruise_and_brakes_before_support_limit(self):
        slope = SimpleNamespace(z=lambda xy, reference: -.08 * xy[1])
        self.assertEqual(supported_cruise_speed(slope, (0., 0., .25), (3., 0.), .25, 1.1), 1.1)
        self.assertEqual(supported_cruise_speed(slope, (0., 0., .25), (0., 3.), .25, 1.1), .52)
        self.assertEqual(supported_cruise_speed(slope, (0., 0., .33), (0., 3.), .25, 1.1), .18)
