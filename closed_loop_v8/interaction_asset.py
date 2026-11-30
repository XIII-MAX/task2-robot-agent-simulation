"""Load a reviewed task asset into the existing patrol stage."""

import hashlib
from pathlib import Path

import numpy as np


def mount_lane_asset(stage, path, specification, position):
    from isaacsim.core.prims import SingleRigidPrim
    from pxr import Gf, Usd, UsdGeom, UsdPhysics

    asset = Path(specification['usd'])
    with asset.open('rb') as source:
        if hashlib.file_digest(source, 'sha256').hexdigest() != specification['sha256']:
            raise ValueError('interaction asset digest does not match the reviewed profile')
    asset_stage = Usd.Stage.Open(str(asset))
    source_root = asset_stage.GetDefaultPrim()
    if (UsdGeom.GetStageUpAxis(asset_stage) != UsdGeom.Tokens.z
            or UsdGeom.GetStageMetersPerUnit(asset_stage) != 1.
            or not source_root.HasAPI(UsdPhysics.RigidBodyAPI)):
        raise ValueError('interaction asset must have a meter-scale Z-up rigid root')
    root = UsdGeom.Xform.Define(stage, path)
    root.GetPrim().GetReferences().AddReference(str(asset), source_root.GetPath())
    root.AddTranslateOp().Set(Gf.Vec3d(*map(float, position)))
    root.GetPrim().SetCustomDataByKey('taskAssetId', specification['id'])
    return SingleRigidPrim(prim_path=path, name=specification['id'])


def fits_lane_envelope(size, specification=None):
    if len(size) != 3 or not np.isfinite(size).all():
        return False
    if .025 <= float(max(size)) <= .075:
        return True
    if not specification:
        return False
    # The world-aligned extent may grow when the object rotates. Include
    # its full diagonal, and keep the native range checks as the first gate.
    dimensions = specification['dimensions_m']
    return .02 <= min(size) and max(size) <= np.linalg.norm(dimensions) + .005
