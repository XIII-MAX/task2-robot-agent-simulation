import unittest
import hashlib,json,tempfile
from pathlib import Path
from unittest.mock import patch
import numpy as np
from closed_loop_v8.alignment import SceneAlignment
from tools_v8.blur_lab_distill import geometry_hash
from tools_v8.blur_lab_download import download


class TestBlurLab(unittest.TestCase):
    def test_model_download_never_trusts_preallocated_hub_cache(self):
        content=b'actual downloaded model';name='unet/diffusion_pytorch_model.safetensors';digest=hashlib.sha256(content).hexdigest()
        with tempfile.TemporaryDirectory() as folder:
            root=Path(folder);model=root/'model';cache=model/'.cache/huggingface/download/unet';cache.mkdir(parents=True)
            fake_prefix=cache/('cache.'+digest+'.incomplete');fake_prefix.write_bytes(b'\0'*12)
            tree=root/'tree.json';tree.write_text(json.dumps([{'type':'file','path':name,'size':len(content),'lfs':{'oid':digest}}]))
            def transfer(args,**kwargs):
                Path(args[-1]).write_bytes(content)
                return type('Reply',(),{'returncode':0})()
            with patch('tools_v8.blur_lab_download.FILES',[name]),patch('tools_v8.blur_lab_download.subprocess.run',side_effect=transfer):download(tree,model)
            self.assertEqual((model/name).read_bytes(),content);self.assertEqual(fake_prefix.read_bytes(),b'\0'*12)
            self.assertTrue((model/'download_manifest.json').is_file())

    def test_full_size_wrong_weight_cannot_create_verified_manifest(self):
        name='unet/diffusion_pytorch_model.safetensors'
        with tempfile.TemporaryDirectory() as folder:
            root=Path(folder);model=root/'model';(model/'unet').mkdir(parents=True);(model/name).write_bytes(b'\0'*8)
            (model/'download_manifest.json').write_text('{"revision":"previously_verified"}')
            tree=root/'tree.json';tree.write_text(json.dumps([{'type':'file','path':name,'size':8,'lfs':{'oid':hashlib.sha256(b'correct!').hexdigest()}}]))
            with patch('tools_v8.blur_lab_download.FILES',[name]),self.assertRaisesRegex(ValueError,'SHA256 mismatch'):download(tree,model)
            self.assertFalse((model/'download_manifest.json').exists())

    def test_appearance_edits_preserve_every_hashed_geometry_field(self):
        names=['x','y','z','scale_0','scale_1','scale_2','rot_0','rot_1','rot_2','rot_3','opacity','f_dc_0','f_dc_1','f_dc_2']
        original=np.zeros(5,dtype=[(n,'<f4') for n in names]);edited=original.copy()
        edited['f_dc_0'][2]=.3
        self.assertEqual(geometry_hash(original),geometry_hash(edited))
        for name in names[:11]:
            changed=edited.copy();changed[name][1]=1
            self.assertNotEqual(geometry_hash(original),geometry_hash(changed),name)

    def test_frozen_camera_projection_is_invariant_to_scene_alignment(self):
        alignment=SceneAlignment.from_dict({'scale':7.,'rotation':[[0,-1,0],[1,0,0],[0,0,1]],'translation':[10,-20,5]})
        source_point=np.array([1.,2.,3.]);eye_world=np.array([4.,-10.,1.]);r_camera_world=np.eye(3)
        eye_source=alignment.inverse(eye_world);r_camera_source=alignment.rotation.T@r_camera_world
        point_camera_source=r_camera_source.T@(source_point-eye_source)
        point_camera_world=r_camera_world.T@(alignment.transform(source_point)-eye_world)
        np.testing.assert_allclose(point_camera_source/point_camera_source[2],point_camera_world/point_camera_world[2])
