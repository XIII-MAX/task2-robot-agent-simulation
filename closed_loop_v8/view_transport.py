"""Binary camera frames and the optional NVENC backend."""
import ctypes
import json
import os
from pathlib import Path
import struct
import uuid


VIEW_MIME = 'application/vnd.atlas.view'


def pack_view(result):
    frame = result['h264']
    meta = json.dumps({key: value for key, value in result.items() if key != 'h264'}).encode()
    return struct.pack('!I', len(meta)) + meta + frame


class ViewEncoder:
    def __init__(self, resolution, gpu, qp):
        default = Path(__file__).resolve().parents[2] / 'runtime' / 'atlas-view-nvenc.so'
        self.library = ctypes.CDLL(os.environ.get('ATLAS_VIEW_NVENC', str(default)))
        self.library.atlas_nvenc_open.argtypes = [ctypes.c_int] * 4
        self.library.atlas_nvenc_open.restype = ctypes.c_void_p
        self.library.atlas_nvenc_frame_v2.argtypes = [
            ctypes.c_void_p, ctypes.c_void_p, ctypes.c_int, ctypes.c_int,
            ctypes.POINTER(ctypes.c_void_p), ctypes.POINTER(ctypes.c_int)
        ]
        self.library.atlas_nvenc_frame_v2.restype = ctypes.c_int
        self.library.atlas_nvenc_close.argtypes = [ctypes.c_void_p]
        self.library.atlas_nvenc_close.restype = None
        self.handle = self.library.atlas_nvenc_open(*resolution, gpu, qp)
        if not self.handle:
            raise RuntimeError('H.264 hardware encoder is unavailable')
        self.stream = uuid.uuid4().hex
        self.sequence = 0
        self.last_frame = None

    def encode(self, rgba, reference):
        output = ctypes.c_void_p()
        key = ctypes.c_int()
        force_key = self.last_frame is None or reference != self.last_frame
        size = self.library.atlas_nvenc_frame_v2(
            self.handle, rgba.ctypes.data, rgba.strides[0], force_key, ctypes.byref(output), ctypes.byref(key)
        )
        if size <= 0:
            raise RuntimeError(f'NVENC failed to encode camera frame ({size})')
        self.sequence += 1
        self.last_frame = f'{self.stream}-{self.sequence}'
        return {'h264': ctypes.string_at(output, size), 'frame_id': self.last_frame, 'key_frame': bool(key.value)}

    def close(self):
        if self.handle:
            self.library.atlas_nvenc_close(self.handle)
            self.handle = None
