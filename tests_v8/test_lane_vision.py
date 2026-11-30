from concurrent.futures import Future
from types import SimpleNamespace
import unittest
from unittest.mock import Mock

import numpy as np

from closed_loop_v8.lane_vision import LaneVision, parse_observation, pixel_ray
from closed_loop_v8.cooperation import CooperativeActor, LocalRouter
from closed_loop_v8.exploration import patrol_pair_progress


class LaneVisionTest(unittest.TestCase):
    def test_ground_patrol_waits_for_paired_drone_report_and_returns_confirmation(self):
        pair = dict(id='P1', air='U1', ground='G1', air_sector='U-P1', ground_sector='G-P1')
        sectors = [dict(id=pair[key],kind=kind,position=[4.,0.],patrol_pair='P1')
                   for key,kind in (('air_sector','aerial'),('ground_sector','ground'))]
        fleet = {'U1':'aerial','G1':'ground','U2':'aerial'}
        local = {'exploration':{'sectors':sectors,'patrol_pairs':[pair]}}
        log = Mock()
        actors = {name:CooperativeActor(name,kind,fleet,local,log) for name,kind in fleet.items()}
        positions = {'U1':dict(position=[-4.,0.,10.]),'G1':dict(position=[0.,0.,0.]),
                     'U2':dict(position=[9.,0.,10.])}
        router = LocalRouter(fleet,log,radius=30)
        air, ground = actors['U1'].search, actors['G1'].search
        for name, actor in actors.items():
            actor.search.advance(0.,positions[name])
        self.assertFalse(ground.candidates(0.))
        air.select('U-P1',dict(owner='U1',response_id='air'),0.)
        router.publish('U1',actors['U1'].drain_outbox(),positions,0.)
        router.deliver(actors,positions,.1)
        self.assertFalse(ground.candidates(.1))
        positions['U1']['position'][0]=4.
        air.advance(1.,positions['U1'])
        router.publish('U1',actors['U1'].drain_outbox(),positions,1.)
        self.assertFalse(ground.candidates(1.))
        router.deliver(actors,positions,1.1)
        self.assertEqual([sector['id'] for sector in ground.candidates(1.1)],['G-P1'])
        self.assertEqual(ground.partner_report['source'],'U1')
        self.assertEqual(patrol_pair_progress([pair],actors)['confirmed'],0)
        ground.select('G-P1',dict(owner='G1',response_id='ground'),1.1)
        router.publish('G1',actors['G1'].drain_outbox(),positions,1.1)
        router.deliver(actors,positions,1.2)
        positions['G1']['position'][0]=4.
        ground.advance(2.,positions['G1'])
        router.publish('G1',actors['G1'].drain_outbox(),positions,2.)
        router.deliver(actors,positions,2.1)
        self.assertEqual(patrol_pair_progress([pair],actors)['confirmed'],1)
        self.assertEqual(air.partner_report['source'],'G1')
        self.assertEqual({(row['source'],row['destination']) for row in router.public_messages if row.get('patrol_pair')},
                         {('U1','G1'),('G1','U1')})

    def test_box_requires_valid_image_coordinates(self):
        self.assertEqual(parse_observation({'status':'blocked','bbox':[10,20,30,40],'reason':'占道'})['status'],'blocked')
        for box in ([1500,0,1000,10], [50,40,30,10], [-1,1,10,30], [0,0,True,100]):
            with self.assertRaises(ValueError):
                parse_observation({'status':'blocked','bbox':box,'reason':'占道'})

    def test_aerial_evidence_is_accepted_only_from_the_ground_scout_own_pair(self):
        pair = dict(id='P2', air='U2', ground='G2', air_sector='U-P2', ground_sector='G-P2')
        settings = {'exploration': {'sectors': [], 'patrol_pairs': [pair]}}
        actor = CooperativeActor('G2','ground',{'G2':'ground','U2':'aerial','U3':'aerial'},settings,Mock())
        for source, recipient, message_id in [('U3','G2','wrong_peer'), ('U2','G3','wrong_recipient'), ('U2','G2','valid')]:
            actor.receive(dict(id=message_id,source=source,kind='LANE_EVIDENCE',sent_at=1.,ttl=5,
                               body={'recipient':recipient,'patrol_pair':'P2'}), 1.1)
            if message_id != 'valid':
                self.assertIsNone(actor.lane_evidence)
        self.assertEqual(actor.lane_evidence['message_id'],'valid')

    def test_projected_ray_points_at_optical_axis_and_preserves_image_y(self):
        intrinsics = np.array([[10.,0.,50.],[0.,10.,40.],[0.,0.,1.]])
        np.testing.assert_allclose(pixel_ray((50.,40.),intrinsics,np.eye(3)),[0.,0.,-1.])
        self.assertLess(pixel_ray((50.,45.),intrinsics,np.eye(3))[1],0.)

    def test_dispatch_requires_two_observations_of_the_same_rigid_body(self):
        lane = LaneVision.__new__(LaneVision)
        lane.scout = 'G4'
        lane.phase = 'inspecting'
        lane.log = Mock()
        lane.maintenance = Mock()
        lane.confirmation = None
        lane.current_sample = {'image':'frames/G4_900000.jpg','sha256':'native'}
        lane._associate = Mock(side_effect=[
            dict(collider='/World/Object1',position=[0,0,0],range_hits=4),
            dict(collider='/World/Object2',position=[0,0,0],range_hits=3),
            dict(collider='/World/Object2',position=[0,0,0],range_hits=7),
        ])
        actor = SimpleNamespace(start_receipt={'owner':'G4','mode':'live'})
        for tick in (10,20,30):
            lane.future = Future()
            lane.future.set_result(({'status':'blocked','bbox':[10,20,30,40],'reason':'占道'},
                                    {'owner':'G4','mode':'live','response_id':str(tick)}))
            lane._receive(tick/30,tick,actor,{})
            if tick != 30:
                lane.maintenance.deploy.assert_not_called()
        self.assertEqual(lane.maintenance.deploy.call_args.args[0]['collider'],'/World/Object2')
        self.assertEqual(lane.phase,'responding')

    def test_range_vetoes_a_false_clear_reply(self):
        lane = LaneVision.__new__(LaneVision)
        lane.scout, lane.phase, lane.clear_frames = 'G4', 'inspecting', 1
        lane.log, lane.maintenance = Mock(), Mock()
        lane.current_sample = {'image':'frames/G4_900000.jpg','sha256':'native'}
        lane._lane_roi = Mock(return_value=[0,0,20,20])
        lane._associate = Mock(return_value={'collider':'/World/Item'})
        lane.future = Future()
        lane.future.set_result(({'status':'clear','bbox':None,'reason':'空旷'},{'owner':'G4'}))
        lane._receive(1.,30,None,{})
        self.assertEqual(lane.clear_frames,0)
        self.assertEqual(lane.phase,'inspecting')
        lane.maintenance.deploy.assert_not_called()

    def test_pilot_requires_the_paired_aircraft_to_report_the_same_asset(self):
        lane = LaneVision.__new__(LaneVision)
        lane.scout, lane.phase = 'G2', 'inspecting'
        lane.log, lane.maintenance, lane.air = Mock(), Mock(), SimpleNamespace(bundle=None)
        lane.current_sample = {'image':'frames/G2_900000.jpg','sha256':'native'}
        lane.interaction_asset = {'id':'parts_box_001'}
        lane.confirmation = '/World/Box'
        hit = {'collider':'/World/Box','asset_id':'parts_box_001','position':[1,2,3],'range_hits':4}
        lane._associate = Mock(return_value=hit)
        for packet in (None, dict(hit, collider='/World/DifferentBox', observer='U2'), dict(hit, observer='U2')):
            actor = SimpleNamespace(lane_evidence=packet, start_receipt={'owner':'G2','mode':'live'})
            lane.future = Future()
            lane.future.set_result(({'status':'blocked','bbox':[10,20,30,40],'reason':'占道'},
                                    {'owner':'G2','mode':'live','response_id':'observation'}))
            lane._receive(1.,30,actor,{})
            if packet is None or packet['collider'] != hit['collider']:
                lane.maintenance.deploy.assert_not_called()
        lane.maintenance.deploy.assert_called_once()
        self.assertEqual(lane.maintenance.deploy.call_args.args[0]['asset_id'],'parts_box_001')
