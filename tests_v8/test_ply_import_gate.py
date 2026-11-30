import json
from pathlib import Path
import tempfile
import unittest

from closed_loop_v8.scene_catalog import catalog, public_catalog, verify_selected_scene
from closed_loop_v8.scene_physics_import import file_hash, physics_files


class PlyImportGateTest(unittest.TestCase):
    def test_registered_scene_needs_receipt_and_colliders_cannot_change_behind_it(self):
        with tempfile.TemporaryDirectory() as folder:
            root = Path(folder)
            config = root/'scene_config.json'
            assets = {key:str(root/key) for key in ('scene_usd','terrain_npz','obstacle_mesh_npz','navigation_map')}
            for path in assets.values():
                Path(path).write_text(path)
            config.write_text(json.dumps(assets))
            index = root/'scene_index.json'
            body = {'scene_config':str(config),'source_ply_sha256':'source'}
            index.write_text(json.dumps(body))
            entry = {'id':'new','label':'Imported','index':str(index),'physics_policy':{}}
            self.assertFalse(public_catalog([entry],root/'other.json')[0]['available'])
            with self.assertRaisesRegex(ValueError,'缺少首次导入物理验收'):
                verify_selected_scene(entry)

            body['physics_import'] = {'version':1,'source_ply_sha256':'source', 'native':{
                'passed':True,'native_physx':True,'terrain_ray_hits':1,'obstacle_ray_hits':1,
                'ground_contact':True,'config_sha256':file_hash(config)},
                'asset_sha256':{key:file_hash(path) for key,path in physics_files(config,assets).items()}}
            index.write_text(json.dumps(body))
            self.assertTrue(public_catalog([entry],root/'other.json')[0]['available'])
            verify_selected_scene(entry)
            Path(assets['obstacle_mesh_npz']).write_text('changed')
            with self.assertRaisesRegex(ValueError,'物理资产已变化'):
                verify_selected_scene(entry)

    def test_deployed_legacy_is_pinned_and_direct_menu_entry_cannot_bypass_gate(self):
        with tempfile.TemporaryDirectory() as folder:
            root = Path(folder)
            policy = root/'config'
            policy.mkdir()
            base = root/'old.json'
            base.write_text('{}')
            index = root/'old_index.json'
            index.write_text(json.dumps({'scene_config':str(base)}))
            new = root/'new_index.json'
            new.write_text(index.read_text())
            (policy/'scenes.json').write_text(json.dumps({'scenes':[dict(id='new',label='New',index=str(new))]}))
            (policy/'scene_physics_legacy.json').write_text(json.dumps(
                {str(index):dict(index_sha256=file_hash(index),config_sha256=file_hash(base))}))
            old,added = catalog(root,index)
            verify_selected_scene(old)
            with self.assertRaisesRegex(ValueError,'缺少首次导入物理验收'):
                verify_selected_scene(added)
            base.write_text('{"changed":true}')
            with self.assertRaisesRegex(ValueError,'缺少首次导入物理验收'):
                verify_selected_scene(old)
