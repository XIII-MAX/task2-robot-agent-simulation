"""Paired native camera evidence for a road segment shared by a drone and a ground scout."""

from concurrent.futures import ThreadPoolExecutor
import hashlib
import json
import math

import numpy as np
from PIL import Image

from .geometry import camera_quaternion, quaternion_matrix
from .maintenance import LANE_Y
from .models import AgentModel
from .sensors import lidar_scan


AIR_CAMERA = '/World/Cameras/PatrolAirEvidence'
AIR_PROMPT = (
    'Inspect this real overhead camera view of the paved lane between the yellow markings. '
    'Report a clearly visible small loose physical object in the lane as blocked. Do not report '
    'paint, shadows, texture, or yellow markings. For blocked give a tight bbox normalized to '
    '0..1000. Return clear only if the lane is visible and empty, and uncertain if ambiguous. '
    'Return one JSON object with status, bbox (null unless blocked), and a short Chinese reason.'
)


class AirGroundEvidence:
    def __init__(self, lane, robot, profile):
        from isaacsim.sensors.camera import Camera

        self.lane = lane
        self.robot = robot
        self.client = AgentModel(robot, lane.log, profile)
        self.camera = Camera(AIR_CAMERA, resolution=(960, 540))
        self.camera.initialize()
        self.camera.set_clipping_range(.1, 600.)
        self.worker = ThreadPoolExecutor(max_workers=1)
        self.future = None
        self.tries = 0
        self.sample = None
        self.last = None
        self.candidate = None
        self.bundle = None
        self.incident_bundle = None
        self.phase = 'waiting'

    def pose(self, state):
        eye = np.asarray(state['position'], dtype=float) + [0., 0., -.045]
        aim = self.lane.origin + [.43, LANE_Y, .025]
        orientation = camera_quaternion(eye, aim)
        distance = float(np.linalg.norm(aim - eye))
        # Frame the known patrol segment with the onboard gimbal. The fixture
        # position and its collider play no part in camera aiming.
        self.camera.set_focal_length(distance * 2.0955 / 1.7)
        self.camera.set_world_pose(position=eye, orientation=orientation, camera_axes='usd')
        return {'eye': eye.tolist(), 'rotation': quaternion_matrix(orientation).tolist(),
                'intrinsics': np.asarray(self.camera.get_intrinsics_matrix()).tolist(),
                'observer': self.robot, 'ray_range': distance + 2.,
                'position': list(state['position']), 'orientation': list(state['orientation'])}

    def save(self, sample, tick, now, suffix):
        rgb = np.asarray(self.camera.get_rgba())[:, :, :3].astype(np.uint8)
        if rgb.shape != (540, 960, 3) or rgb.mean() < 1.:
            raise RuntimeError('空中相机未返回有效原生画面')
        index = 800000 + self.tries if suffix == 'scout' else 700000 + len(self.lane.shots)
        file = f'frames/{self.robot}_{index:06d}.jpg'
        path = self.lane.output / file
        Image.fromarray(rgb).save(path, quality=96)
        raw = path.read_bytes()
        sample.update(image=file, sha256=hashlib.sha256(raw).hexdigest(),
                      sim_time=now, tick=tick)
        return raw

    def advance(self, now, tick, states, actors):
        actor = actors[self.robot]
        peer = actors[self.lane.scout]
        if self.phase in ('clear', 'uncertain', 'delivered') or not actor.search.pair_arrival:
            return
        if self.phase == 'reported':
            if peer.lane_evidence:
                self.phase = 'delivered'
            elif now - self.candidate['reported_at'] >= 2.:
                self.phase = 'uncertain'
            return
        if self.future is not None:
            if not self.future.done():
                return
            pending, self.future = self.future, None
            try:
                result, receipt = pending.result()
                self.last = dict(result, receipt=receipt, image=self.sample['image'], sim_time=now)
                self.lane.log.write(event='air_lane_vision_response', observer=self.robot,
                                    sample=self.sample, **self.last)
                if result['status']=='blocked':
                    hit = self.lane._associate(result['bbox'], self.sample)
                    if hit:
                        self.candidate = dict(position=hit['position'], collider=hit['collider'],
                                              range_hits=hit['range_hits'], receipt=receipt,
                                              image=self.sample['image'], image_sha256=self.sample['sha256'],
                                              observer=self.robot, reported_at=now, tick=self.sample['tick'])
                        pair = actor.search.pair
                        actor.emit('LANE_EVIDENCE', dict(self.candidate, recipient=self.lane.scout,
                                   patrol_pair=pair['id'], summary=f'{self.robot} 空中识别到疑似占道物，请地面复核。'))
                        self.phase = 'reported'
                        return
                elif result['status']=='clear' and not self.lane._associate(self.lane._lane_roi(self.sample),self.sample):
                    self.phase = 'clear'
                    return
            except (ValueError, RuntimeError, TimeoutError) as error:
                self.lane.log.write(event='air_lane_vision_failed', observer=self.robot, sim_time=now, reason=str(error))
            if self.tries>=3:
                self.phase = 'uncertain'
                return
        self.tries += 1
        self.phase = 'inspecting'
        try:
            self.sample = self.pose(states[self.robot])
            for _ in range(3):
                self.lane.adapter.world.render()
            raw = self.save(self.sample, tick, now, 'scout')
        except (ValueError, RuntimeError, OSError) as error:
            self.phase = 'uncertain'
            self.lane.log.write(event='air_lane_capture_failed', observer=self.robot, sim_time=now, reason=str(error))
            return
        self.lane.log.write(event='air_lane_camera_observation', **self.sample)
        self.future = self.worker.submit(self.lane._recognize, raw, tick, False, self.client, AIR_PROMPT)

    def synchronized(self, ground, air, states):
        evidence = dict(tick=ground['tick'], sim_time=ground['sim_time'], ground=ground, air=air)
        if air['tick']!=ground['tick'] or not math.isclose(air['sim_time'],ground['sim_time']):
            raise ValueError('空地取证时间不一致')
        scan_dir = self.lane.output / 'evidence'
        scan_dir.mkdir(exist_ok=True)
        for sample, kind in ((ground, 'ground'), (air, 'air')):
            actor = sample['observer']
            scan = lidar_scan(states[actor], self.lane.query.raycast_closest, ground['sim_time'],
                              beams=36, max_range=40. if kind=='ground' else 300., nadir=kind=='air')
            file = f'evidence/tick_{ground["tick"]}_{actor}_lidar.json'
            raw = json.dumps(scan, allow_nan=False).encode()
            (self.lane.output / file).write_bytes(raw)
            evidence[kind+'_lidar'] = dict(path=file, sha256=hashlib.sha256(raw).hexdigest(),
                                          hits=scan['valid_hits'])
        self.bundle = evidence
        self.lane.log.write(event='synchronized_lane_evidence', **evidence)

    def snapshot(self):
        return dict(robot=self.robot, phase=self.phase, last=self.last,
                    candidate=self.candidate, bundle=self.incident_bundle or self.bundle)

    def close(self):
        self.worker.shutdown(wait=True, cancel_futures=True)
        if self.lane.adapter.stage.GetPrimAtPath(AIR_CAMERA):
            self.lane.adapter.stage.RemovePrim(AIR_CAMERA)
