"""Real image decisions and calibrated range association for the same lane object."""

import base64
from concurrent.futures import ThreadPoolExecutor
import hashlib
import io
import math
from pathlib import Path

import numpy as np
from PIL import Image

from .geometry import camera_quaternion, quaternion_matrix
from .interaction_asset import fits_lane_envelope, mount_lane_asset
from .maintenance import LANE_Y, PICKUP
from .maintenance_site import factory_site
from .models import AgentModel


FIXTURES = '/World/LaneInspection'
VISION_CAMERA = '/World/Cameras/PatrolLaneInspection'
PROMPT = (
    'You are inspecting the marked road lane using this actual robot camera image. '
    'The operational lane is the ground corridor between the two yellow side markings. '
    'If a distinct physical object blocks that corridor, return one JSON object with status "blocked", '
    'bbox [left, top, right, bottom] in coordinates normalized from 0 to 1000, '
    'and reason describing the visual evidence in Chinese. Do not classify paint, floor texture, '
    'background, or objects outside the marked lane as obstructions. Return status "clear" with bbox null '
    'only when the corridor is visible and clear. If you cannot tell, return "uncertain" with bbox null. '
    'Give a tight image box for the physical item, never world coordinates. Return JSON only.'
)
RECHECK_PROMPT = (
    'This is an actual close-up from the robot camera of the previously obstructed road patch. '
    'Is there still a loose package on the pavement in this close-up? Inspect the pavement, '
    'not painted markings, shadows, or fixed equipment outside the patch. Return a short JSON object: '
    'status "clear" if the surface here is empty, "blocked" if a package remains, or "uncertain". '
    'Give bbox [left,top,right,bottom] normalized to 0..1000 only when blocked, otherwise bbox null. '
    'Use a short factual reason in Chinese. JSON only.'
)


def parse_observation(result):
    status = result.get('status')
    reason = result.get('reason')
    box = result.get('bbox')
    if status not in ('blocked', 'clear', 'uncertain') or not isinstance(reason, str) or not reason.strip():
        raise ValueError('invalid vision response')
    if status != 'blocked':
        if box is not None:
            raise ValueError('a non-blocked lane must not designate a target')
    elif (not isinstance(box, list) or len(box)!=4
          or any(type(v) not in (int, float) or not math.isfinite(v) or not 0<=v<=1000 for v in box)
          or box[0]>=box[2] or box[1]>=box[3]):
        raise ValueError('invalid vision bounding box')
    return dict(status=status, bbox=box, reason=reason.strip()[:200])


def pixel_ray(pixel, intrinsics, rotation):
    u, v = pixel
    ray = rotation @ np.array([(u-intrinsics[0,2])/intrinsics[0,0],
                               -(v-intrinsics[1,2])/intrinsics[1,1], -1.])
    return ray / np.linalg.norm(ray)


class LaneVision:
    """Inspect one assigned lane from a ground scout while other Agents patrol."""

    def __init__(self, adapter, maintenance, output, profile, log):
        from isaacsim.core.api.objects import DynamicCuboid
        from isaacsim.sensors.camera import Camera
        from omni.physx import get_physx_scene_query_interface

        self.adapter, self.maintenance, self.output, self.log = adapter, maintenance, Path(output), log
        config = adapter.scenario['vision_maintenance']
        self.interaction_asset = config.get('interaction_asset')
        self.scout = config['scout']
        self.origin, _ = factory_site(adapter.scenario)
        self.station = np.asarray(config['station_xy'], dtype=float)
        if not adapter.surface_map.is_safe(self.station):
            raise ValueError('camera station is outside the audited road')
        self.client = AgentModel(self.scout, log, profile)
        self.worker = ThreadPoolExecutor(max_workers=1)
        self.future = None
        self.phase = 'patrolling' if config.get('patrol_required') else 'approaching'
        self.error = None
        self.report = None
        self.last = None
        self.shots = []
        self.confirmation = None
        self.attempts = 0
        self.air = None
        self.clear_frames = 0
        self.next_sample = 0.
        self.fixture = None
        self.fixture_initialized = False
        self.query = get_physx_scene_query_interface()
        self.camera = Camera(VISION_CAMERA, resolution=(960,540))
        self.camera.initialize()
        self.camera.set_focal_length(2.35)
        self.camera.set_clipping_range(.025,90.)
        maintenance.prepare_worksite(self.origin)
        if config.get('test_obstruction', True):
            asset = self.interaction_asset
            if asset:
                position = self.origin + [PICKUP[0]+asset['spawn_offset_x_m'], LANE_Y,
                                          asset['dimensions_m'][2]/2]
                self.fixture = mount_lane_asset(self.adapter.stage, FIXTURES+'/Item', asset, position)
            else:
                offset = float(np.random.default_rng(config.get('fixture_seed')).uniform(-.08, .08))
                position = self.origin + [PICKUP[0]+offset, LANE_Y, PICKUP[2]]
                self.fixture = DynamicCuboid(FIXTURES+'/Item', name='lane_item', position=position,
                                             size=.0515, color=np.array([.98,.15,.03]), mass=.065)
            if asset:
                self.log.write(event='lane_interaction_asset_mounted', asset_id=asset['id'],
                               asset_sha256=asset['sha256'], prim=FIXTURES+'/Item')
            self.log.write(event='lane_fixture_placed', prim=FIXTURES+'/Item',
                           position_world=position.tolist())

    @property
    def passed(self):
        return self.phase in ('clear_lane', 'verified')

    def command(self, actor):
        if self.phase == 'approaching' and actor.started:
            return dict(skill='move', target=self.station.tolist(), role='lane_inspection', origin=actor.start_receipt)
        return dict(skill='hold', reason='lane_camera_inspection')

    def prepare_fixture(self):
        if self.fixture is not None and not self.fixture_initialized:
            self.fixture.initialize()
            self.fixture_initialized = True

    def _sample(self, now, tick, state, states):
        # Mount the gimbal relative to the measured scout position. The aim is the
        # operator's lane center, independent of any fixture or previous result.
        eye = np.asarray(state['position'], dtype=float) + quaternion_matrix(state['orientation']) @ np.array([.29,0.,.54])
        lane = self.origin + [.36,LANE_Y,.015]
        orientation = camera_quaternion(eye, lane)
        self.camera.set_world_pose(position=eye, orientation=orientation, camera_axes='usd')
        air_sample = self.air.pose(states[self.air.robot]) if self.air else None
        for _ in range(3):
            self.adapter.world.render()
        rgb = np.asarray(self.camera.get_rgba())[:, :, :3].astype(np.uint8)
        if rgb.shape != (540,960,3) or rgb.mean()<1.:
            raise RuntimeError('lane camera did not render a native RGB frame')
        full_image = Image.fromarray(rgb)
        file = f'frames/{self.scout}_{900000+len(self.shots):06}.jpg'
        self.current_sample = dict(image=file, sim_time=now, tick=tick, eye=eye.tolist(),
                                   rotation=quaternion_matrix(orientation).tolist(),
                                   intrinsics=np.asarray(self.camera.get_intrinsics_matrix()).tolist(),
                                   observer=self.scout, position=list(state['position']),
                                   orientation=list(state['orientation']))
        image = full_image
        recheck = self.phase == 'verifying'
        if recheck:
            position = np.asarray(self.report['position'],dtype=float) - self.origin
            low = [position[0]-.17, position[1]-.15, 0.]
            high = [position[0]+.17, position[1]+.15, .08]
            box = self._project_box(self.current_sample,low,high)
            pixel_box = tuple(int(a*b/1000) for a,b in zip(box,(960,540,960,540)))
            if pixel_box[2]-pixel_box[0]<24 or pixel_box[3]-pixel_box[1]<24:
                raise RuntimeError('original incident is not framed for a reliable recheck')
            image = full_image.crop(pixel_box)
            full = f'frames/{self.scout}_{910000+len(self.shots):06}.jpg'
            full_image.save(self.output/full,quality=95)
            self.current_sample.update(full_image=full,crop_pixels=list(pixel_box))
        stream = io.BytesIO()
        image.save(stream,format='JPEG',quality=95)
        raw = stream.getvalue()
        (self.output/file).write_bytes(raw)
        self.current_sample['sha256'] = hashlib.sha256(raw).hexdigest()
        self.shots.append(self.current_sample)
        self.log.write(event='lane_camera_observation', **self.current_sample)
        if air_sample is not None:
            self.air.save(air_sample, tick, now, 'synchronized')
            self.air.synchronized(self.current_sample, air_sample, states)
        candidate = self.air.candidate if self.air and self.air.phase == 'delivered' and not recheck else None
        prompt = (PROMPT + ' The paired drone has reported a candidate. Confirm or reject it from your own RGB image. '
                  'You must only use this image for the bounding box.' if candidate else None)
        self.future = self.worker.submit(self._recognize, raw, tick, recheck, None, prompt)

    def _recognize(self, image, tick, recheck, client=None, prompt=None):
        client = client or self.client
        response = client.turn(
            [{'role':'user','content':[
                {'type':'text','text':prompt or (RECHECK_PROMPT if recheck else PROMPT)},
                {'type':'image_url','image_url':{'url':'data:image/jpeg;base64,'+base64.b64encode(image).decode()}},
            ]}], layer='visual_inspection', tick=tick)
        result = parse_observation(client.content_json(response.get('content')))
        receipt = client.last_receipt
        if not receipt or not receipt.get('response_id'):
            raise ValueError('vision reply lacks a real model receipt')
        return result, receipt

    def _first_external_hit(self, eye, direction, observer=None, ray_range=4.):
        nearest = None
        owner = '/World/Robots/'+(observer or self.scout)

        def consider(hit):
            nonlocal nearest
            path = str(hit.rigid_body or hit.collision)
            if path and path != owner and not path.startswith(owner+'/') and (
                    nearest is None or hit.distance < nearest['distance']):
                p = hit.position
                nearest = dict(path=path,distance=hit.distance,position=(p.x,p.y,p.z))
            return True

        self.query.raycast_all(tuple(eye),tuple(direction),ray_range,consider)
        return nearest

    def _associate(self, box, sample, *, require_unique=True):
        from pxr import Usd, UsdGeom, UsdPhysics

        eye = np.asarray(sample['eye'])
        intrinsics = np.asarray(sample['intrinsics'])
        rotation = np.asarray(sample['rotation'])
        logical_w, logical_h = 960,540
        left,top,right,bottom = (box[0]*logical_w/1000,box[1]*logical_h/1000,
                                 box[2]*logical_w/1000,box[3]*logical_h/1000)
        # The bounding box guides the scan. Ignore stationary road hits and
        # constrain raised rigid contacts to the lane and supported arm workspace.
        padding = 36.
        hits = {}
        for u in np.linspace(max(0.,left-padding),min(logical_w-1.,right+padding),29):
            for v in np.linspace(max(0.,top-padding),min(logical_h-1.,bottom+padding),25):
                direction = pixel_ray((u,v),intrinsics,rotation)
                event = self._first_external_hit(eye, direction, sample.get('observer'), sample.get('ray_range',4.))
                if event is None:
                    continue
                path = event['path']
                point = np.asarray(event['position'],dtype=float)
                local = point-self.origin
                if not (.32 <= local[0] <= .74 and abs(local[1]-LANE_Y) <= .17 and .012 <= local[2] <= .10):
                    continue
                prim = self.adapter.stage.GetPrimAtPath(path)
                if prim.IsValid() and not prim.HasAPI(UsdPhysics.RigidBodyAPI):
                    prim = prim.GetParent()
                if not prim.IsValid() or not prim.HasAPI(UsdPhysics.RigidBodyAPI):
                    continue
                path = str(prim.GetPath())
                hits.setdefault(path,[]).append(point)
        candidates = []
        asset = getattr(self, 'interaction_asset', None)
        bounds = UsdGeom.BBoxCache(Usd.TimeCode.Default(), [UsdGeom.Tokens.default_,UsdGeom.Tokens.render])
        for path, points in hits.items():
            if len(points) < 2:
                continue
            prim = self.adapter.stage.GetPrimAtPath(path)
            aligned = bounds.ComputeWorldBound(prim).ComputeAlignedRange()
            if not fits_lane_envelope(np.asarray(aligned.GetSize()), asset):
                continue
            hit = dict(collider=path, position=np.asarray(aligned.GetMidpoint()).tolist(), range_hits=len(points))
            if asset:
                hit['asset_id'] = prim.GetCustomDataByKey('taskAssetId')
            candidates.append(hit)
        return candidates[0] if candidates and (not require_unique or len(candidates) == 1) else None

    def _lane_has_obstruction(self, sample):
        box = self._lane_roi(sample)
        if getattr(self, 'interaction_asset', None):
            return self._associate(box, sample, require_unique=False) is not None
        return self._associate(box, sample) is not None

    def _project_box(self, sample, low, high):
        eye = np.asarray(sample['eye'])
        intrinsics = np.asarray(sample['intrinsics'])
        rotation = np.asarray(sample['rotation'])
        pixels = []
        for x in (low[0],high[0]):
            for y in (low[1],high[1]):
                for z in (low[2],high[2]):
                    local = rotation.T @ (self.origin + [x,y,z]-eye)
                    pixels.append([(intrinsics[0,2]+intrinsics[0,0]*local[0]/-local[2])/960*1000,
                                   (intrinsics[1,2]-intrinsics[1,1]*local[1]/-local[2])/540*1000])
        return np.clip(np.r_[np.min(pixels,axis=0),np.max(pixels,axis=0)],0.,1000.).tolist()

    def _lane_roi(self, sample):
        return self._project_box(sample,[.30,LANE_Y-.18,0.],[.76,LANE_Y+.18,.105])

    def _receive(self, now, tick, actor, states):
        pending, self.future = self.future, None
        self.next_sample = now+.7
        try:
            result, receipt = pending.result()
        except (ValueError, RuntimeError, TimeoutError) as error:
            self.log.write(event='lane_vision_attempt_failed', observer=self.scout,
                           image=self.current_sample['image'], reason=str(error))
            self.clear_frames = 0
            self.confirmation = None
            return
        self.last = dict(result, image=self.current_sample['image'], receipt=receipt, observer=self.scout,
                         crop_pixels=self.current_sample.get('crop_pixels'))
        self.log.write(event='lane_vision_response', image_sha256=self.current_sample['sha256'], **self.last)
        if result['status'] == 'clear':
            if self._lane_has_obstruction(self.current_sample):
                self.clear_frames = 0
                self.log.write(event='lane_clear_claim_conflicts_with_range', observer=self.scout,
                               image=self.last['image'], receipt=receipt)
                return
            self.clear_frames += 1
            self.confirmation = None
            if self.clear_frames < 2:
                return
            if self.phase == 'verifying':
                self.phase = 'verified'
                self.log.write(event='lane_incident_verified_clear', incident_id=self.report['id'],
                               known_collider=self.report['collider'], image=self.last['image'], receipt=receipt)
            else:
                self.phase = 'clear_lane'
                self.log.write(event='lane_clear_without_dispatch', observer=self.scout, image=self.last['image'],
                               receipt=receipt)
            return
        self.clear_frames = 0
        if self.phase == 'verifying' or result['status'] != 'blocked':
            return
        hit = self._associate(result['bbox'],self.current_sample)
        if hit is None:
            self.confirmation = None
            self.log.write(event='lane_vision_unlocalized', observer=self.scout, image=self.last['image'], receipt=receipt)
            return
        if self.confirmation != hit['collider']:
            self.confirmation = hit['collider']
            return
        air = getattr(self, 'air', None)
        packet = getattr(actor, 'lane_evidence', None) if air else None
        asset = getattr(self, 'interaction_asset', None)
        if asset and (hit.get('asset_id') != asset['id'] or not packet):
            self.log.write(event='lane_interaction_handoff_unconfirmed', observer=self.scout,
                           collider=hit['collider'], air_report_present=bool(packet), sim_time=now)
            return
        if packet and (packet['collider'] != hit['collider'] or math.dist(packet['position'],hit['position'])>.12):
            self.log.write(event='air_ground_candidate_mismatch', air=packet['observer'], ground=self.scout,
                           sim_time=now, ground_collider=hit['collider'], air_collider=packet['collider'])
            return
        self.report = dict(hit, id='A1', observer=self.scout, source='vision_and_calibrated_range',
                           image=self.last['image'], bbox=result['bbox'], description=result['reason'],
                           vision_receipt=receipt, sim_time=now)
        if air and air.bundle:
            air.incident_bundle = dict(air.bundle, ground_receipt=receipt, ground_range=hit,
                                       air_receipt=packet['receipt'] if packet else None,
                                       message_id=packet['message_id'] if packet else None)
            self.report['dual_view_confirmed'] = bool(packet)
            self.log.write(event='air_ground_association', confirmed_at=now, **air.incident_bundle)
        self.log.write(event='lane_incident_confirmed', observation=self.report)
        self.maintenance.deploy(self.report, actor.start_receipt, states, now, tick)
        self.phase = 'responding'

    def advance(self, now, tick, actor, states):
        if self.phase == 'patrolling':
            return
        if self.phase in ('clear_lane','verified','failed') or not actor.started:
            return
        self.prepare_fixture()
        state = states[self.scout]
        if self.phase == 'approaching':
            if math.dist(state['position'][:2],self.station) > .16 or np.linalg.norm(state['velocity'][:2]) > .14:
                return
            self.phase = 'inspecting'
        if self.phase == 'responding':
            if not self.maintenance.complete:
                return
            if not self.maintenance.grasp_verified:
                self.phase = 'failed'
                self.error = 'missing physical grasp evidence for the reported object'
                self.log.write(event='lane_vision_failed', observer=self.scout, reason=self.error)
                return
            self.phase = 'verifying'
            self.attempts = self.clear_frames = 0
        try:
            if self.future is not None:
                if self.future.done():
                    self._receive(now,tick,actor,states)
            elif now >= self.next_sample:
                if self.attempts >= 6:
                    raise RuntimeError('vision inspection could not confirm the lane condition')
                self.attempts += 1
                self._sample(now,tick,state,states)
        except (OSError, ValueError, RuntimeError, TimeoutError) as error:
            self.phase = 'failed'
            self.error = str(error)
            self.log.write(event='lane_vision_failed', observer=self.scout, reason=self.error)

    def snapshot(self):
        snapshot = dict(phase=self.phase, scout=self.scout, last=self.last, error=self.error, incident=self.report,
                        observations=len(self.shots))
        if self.air:
            snapshot['air_ground'] = self.air.snapshot()
        return snapshot

    def close(self):
        if self.air:
            self.air.close()
        self.worker.shutdown(wait=True,cancel_futures=True)
        for path in (VISION_CAMERA,FIXTURES):
            if self.adapter.stage.GetPrimAtPath(path):
                self.adapter.stage.RemovePrim(path)
