import base64
import io
from pathlib import Path
import tempfile
import unittest
from unittest.mock import patch

from closed_loop_v8.ply_upload import (MAX_UPLOAD_BYTES, PlyUploads, UploadError,
                                      read_scale, validate_ply_header)


def gaussian_file(count=1):
    names = ('x','y','z','opacity','f_dc_0','f_dc_1','f_dc_2',
             'scale_0','scale_1','scale_2','rot_0','rot_1','rot_2','rot_3')
    header = '\n'.join(['ply','format binary_little_endian 1.0',f'element vertex {count}',
                        *(f'property float {name}' for name in names),'end_header','']).encode()
    return header + bytes(count*len(names)*4)


class PlyUploadTest(unittest.TestCase):
    def test_header_checks_binary_gaussian_format_and_declared_length(self):
        file = gaussian_file()
        validate_ply_header(file,len(file))
        with self.assertRaisesRegex(UploadError,'数据长度'):
            validate_ply_header(file,len(file)-4)
        with self.assertRaisesRegex(UploadError,'3D Gaussian'):
            mesh = b'ply\nformat binary_little_endian 1.0\nelement vertex 1\nproperty float x\nend_header\n'
            validate_ply_header(mesh,len(mesh)+4)

    def test_optional_scale_must_be_a_json_object(self):
        self.assertEqual(read_scale(base64.b64encode(b'{"reference":1}').decode()),{'reference':1})
        with self.assertRaises(UploadError):
            read_scale('***')
        with self.assertRaises(UploadError):
            read_scale(base64.b64encode(b'[]'))

    def test_request_streams_past_json_limit_and_sets_processing(self):
        with tempfile.TemporaryDirectory() as folder:
            path = Path(folder)
            with patch.dict('os.environ', {'ATLAS_PLY_IMPORT_ROOT':str(path/'uploads')}):
                uploads = PlyUploads(path,path/'index.json')
            file = gaussian_file(1500)
            self.assertGreater(len(file),65536)
            with patch('closed_loop_v8.ply_upload.subprocess.Popen') as launch:
                response = uploads.receive(io.BytesIO(file),len(file),'测试场景')
                job = uploads.root/response['id']
                self.assertEqual((job/'source.ply').read_bytes(),file)
                self.assertFalse((job/'source.ply.part').exists())
                self.assertEqual(response['phase'],'processing')
                self.assertTrue(launch.call_args.kwargs['start_new_session'])
                self.assertTrue(launch.call_args.kwargs['pass_fds'])
            self.assertEqual(uploads.status()['phase'],'failed')
            with self.assertRaises(UploadError) as ctx:
                uploads.receive(io.BytesIO(),MAX_UPLOAD_BYTES+1,'超出大小')
            self.assertEqual(ctx.exception.status,413)
