import unittest
from types import SimpleNamespace
from unittest.mock import Mock, patch

import numpy as np

from closed_loop_v8.cooperation import ContainmentJudge, formation_goal
from closed_loop_v8.patrol_maintenance import PatrolMaintenance, STAGING_SECONDS
from closed_loop_v8.maintenance_site import plan_incident_site
from closed_loop_v8.road_navigation import supported_cruise_speed


class PatrolMaintenanceTest(unittest.TestCase):
    def test_physical_deployment_points_follow_incident_and_require_native_support(self):
        surface = SimpleNamespace(is_safe=lambda xy: True, body_is_clear=lambda xy: True,
                                  z=lambda xy, reference: 6.)
        first = plan_incident_site(surface, [2.,3.,6.025], [], lambda p: True)
        second = plan_incident_site(surface, [2.7,2.8,6.025], [], lambda p: True)
        np.testing.assert_allclose(np.asarray(second.base)-first.base,[.7,-.2,0.])
        np.testing.assert_allclose(np.asarray(second.entry)-first.entry,[.7,-.2,0.])
        alternate = plan_incident_site(surface, [2.,3.,6.025], [],
                                       lambda p: not np.allclose(p,first.base))
        self.assertNotEqual(first.base,alternate.base)
        with self.assertRaisesRegex(ValueError,'no supported H1 entry'):
            plan_incident_site(surface,[2.,3.,6.025],[],lambda p: False)

    def test_franka_requires_an_h1_confirmation_before_requesting_a_pick(self):
        work = PatrolMaintenance(SimpleNamespace(), 'mock', None, Mock())
        work.phase = 'pick_pending'
        work.arm = Mock()
        work.arm.gripper.get_joint_positions.return_value = [.04,.04]
        work._state = Mock(return_value=(np.array([-.58,-.34,1.]),1.,np.array([.52,-.34,.026]),None))
        work._request = Mock()
        with self.assertRaisesRegex(RuntimeError,'pick preconditions'):
            work._advance(1.,30)
        work._request.assert_not_called()
        work.h1_confirmed = True
        work._advance(1.,30)
        self.assertEqual(work._request.call_args.args[0],'remove_obstruction')

    def test_fixed_recovery_pose_is_independent_of_detected_position(self):
        surface = SimpleNamespace(is_safe=lambda xy: True, body_is_clear=lambda xy: True,
                                  z=lambda xy, reference: 6.)
        options = dict(recovery_xy=[2.,3.67],recovery_height=.015)
        first = plan_incident_site(surface,[2.045,3.,6.015],[],lambda p: True,**options)
        second = plan_incident_site(surface,[1.945,3.,6.015],[],lambda p: True,**options)
        self.assertNotEqual(first.base,second.base)
        self.assertEqual(first.drop,second.drop)
        np.testing.assert_allclose(first.drop,[2.,3.67,6.015])
        with self.assertRaisesRegex(ValueError,'no supported H1 entry'):
            plan_incident_site(surface,[2.,3.,6.015],[],lambda p: True,recovery_xy=[3.,5.])

    def test_native_rescan_checks_the_passage_instead_of_the_adjacent_arm(self):
        work = PatrolMaintenance(SimpleNamespace(), 'mock', None, Mock())
        work.origin = np.zeros(3)
        work.report = {'position':[.52,-.34,.027]}
        work.query = Mock()
        def query(start,direction,distance,callback):
            self.assertEqual(direction,(1.,0.,0.))
            self.assertGreater(distance,1.5)
            self.assertLess(abs(start[1]+.34),.19)
            position = SimpleNamespace(x=.52,y=start[1],z=.027)
            callback(SimpleNamespace(rigid_body='/World/PatrolMaintenance/H1/foot',
                                     distance=.01,position=position))
            if abs(start[1]+.34)<.02:
                callback(SimpleNamespace(rigid_body='/World/LaneInspection/Item',distance=.8,position=position))
        work.query.raycast_all.side_effect = query
        hits = work._scan_passage([-.65,-.34,1.])
        self.assertEqual([hit['collider'] for hit in hits],['/World/LaneInspection/Item'])

    def test_franka_gets_the_h1_receipt_and_verified_worksite(self):
        work = PatrolMaintenance(SimpleNamespace(), 'mock', None, Mock())
        work.phase, work.tracked_object, work.h1_confirmed = 'pick_pending', True, True
        work.origin = np.zeros(3)
        work.site = SimpleNamespace(base=(0.,0.,0.))
        work.report = {'position':[.52,-.34,.026]}
        work.rows = {'H1': {'action':'report_obstruction','receipt':{'response_id':'native-h1'}}}
        work.arm = Mock()
        work.arm.gripper.get_joint_positions.return_value = [.04,.04]
        work.arm.get_world_pose.return_value = (np.array([.3,0.,0.]),None)
        work._state = Mock(return_value=(np.array([-.58,-.34,1.]),1.,np.array([.52,-.34,.026]),None))
        work._request = Mock()
        with self.assertRaisesRegex(RuntimeError,'outside its validated'):
            work._advance(1.,30)
        work._request.assert_not_called()
        work.arm.get_world_pose.return_value = (np.zeros(3),None)
        work._advance(1.,30)
        evidence = work._request.call_args.args[1]
        self.assertTrue(evidence['deployment_position_verified'])
        self.assertEqual(evidence['h1_pick_authorization']['response_id'],'native-h1')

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
