import importlib.util
import tempfile
from pathlib import Path
import unittest
import zipfile
import numpy as np


class TestProvenance(unittest.TestCase):
    def test_textured_ground_rejects_missing_uv_before_isaac(self):
        from closed_loop_v8.acceptance import validate_mission_assets
        from PIL import Image
        with tempfile.TemporaryDirectory() as folder:
            root=Path(folder);scene=root/'scene.usdz';terrain=root/'terrain.npz';texture=root/'atlas.png'
            Image.new('RGB',(8,8)).save(texture)
            with zipfile.ZipFile(scene,'w') as z:
                z.writestr('gauss.usda','custom bool omni:nurec:isNuRecVolume = true');z.writestr('field.nurec',b'fixture')
            vertices=np.array([[0,0,0],[1,0,0],[0,1,0]]);faces=np.array([[0,1,2]])
            cfg={'scene_usd':str(scene),'terrain_npz':str(terrain),'terrain_texture':str(texture)}
            np.savez(terrain,vertices=vertices,faces=faces)
            with self.assertRaises(ValueError):validate_mission_assets(cfg)
            np.savez(terrain,vertices=vertices,faces=faces,uv=np.array([[0,0],[1,0],[0,1]]))
            self.assertTrue(validate_mission_assets(cfg))

    def setUp(self):self.assertIsNotNone(importlib.util.find_spec('closed_loop_v8.acceptance'),'acceptance guards absent')

    def test_external_completion_and_text_only_receipt_are_not_model_driven(self):
        from closed_loop_v8.acceptance import live_evidence
        actions=[{'action_id':'v','agent_id':'G1','skill':'verify','status':'succeeded'}]
        self.assertFalse(live_evidence(actions,{},['G1'])['verified'])
        receipt={'owner':'G1','mode':'live','response_id':'r1','provider':'deepseek','model':'chosen'}
        self.assertTrue(live_evidence(actions,{'v':receipt},['G1'])['verified'])
        self.assertFalse(live_evidence(actions,{'v':dict(receipt,mode='mock')},['G1'])['verified'])
        self.assertFalse(live_evidence(actions,{'v':dict(receipt,owner='G2')},['G1'])['verified'])

    def test_production_scene_and_terrain_are_required_before_isaac(self):
        from closed_loop_v8.acceptance import validate_mission_assets
        with tempfile.TemporaryDirectory() as folder:
            with self.assertRaises(ValueError):validate_mission_assets({})
            scene=Path(folder)/'bad.usdz';scene.write_bytes(b'not a USD package')
            terrain=Path(folder)/'terrain.npz';terrain.write_bytes(b'not terrain')
            with self.assertRaises(ValueError):validate_mission_assets({'scene_usd':str(scene),'terrain_npz':str(terrain)})

    def test_nurec_usda_accepts_usd_numeric_and_literal_boolean_forms(self):
        from closed_loop_v8.acceptance import validate_mission_assets
        with tempfile.TemporaryDirectory() as folder:
            scene=Path(folder)/'scene.usdz';terrain=Path(folder)/'terrain.npz'
            np.savez(terrain,vertices=np.array([[0,0,0],[1,0,0],[0,1,0]]),faces=np.array([[0,1,2]]))
            for boolean in ('true','1'):
                with zipfile.ZipFile(scene,'w') as z:
                    z.writestr('gauss.usda','custom bool omni:nurec:isNuRecVolume = '+boolean)
                    z.writestr('scene.nurec',b'field fixture; resolved contents checked by Isaac')
                self.assertTrue(validate_mission_assets({'scene_usd':str(scene),'terrain_npz':str(terrain)}))


if __name__=='__main__':unittest.main()
