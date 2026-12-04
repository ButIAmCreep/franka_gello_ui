"""Lossless uint16 depth wrapper using the pinned ROS RVL implementation."""
from __future__ import annotations

import ctypes
from array import array
from pathlib import Path
import struct
import sys

import numpy as np
from sensor_msgs.msg import CompressedImage


class ArchiveDepthEncoder:
    def __init__(self, library_path: str | Path):
        if sys.byteorder != 'little':
            raise RuntimeError('the pinned compressedDepth RVL payload requires little endian')
        self.library = ctypes.CDLL(str(library_path))
        self.encode = self.library.archive_rvl_encode
        self.encode.argtypes = (ctypes.POINTER(ctypes.c_uint16), ctypes.c_uint32,
                                ctypes.POINTER(ctypes.c_ubyte), ctypes.c_uint32)
        self.encode.restype = ctypes.c_int

    def compress(self, image):
        width, height, step = int(image.width), int(image.height), int(image.step)
        if image.encoding != '16UC1' or width <= 0 or height <= 0 or step < width * 2:
            raise ValueError('depth input must be 16UC1 with a valid row stride')
        if len(image.data) != step * height or width * height > 0x3fffffff:
            raise ValueError('depth input has invalid byte length or dimensions')
        dtype = np.dtype('>u2' if image.is_bigendian else '<u2')
        values = np.ndarray((height, width), dtype=dtype, buffer=memoryview(image.data),
                            strides=(step, 2)).astype(np.uint16, order='C', copy=True)
        count = width * height
        capacity = 3 * count + 16
        output = (ctypes.c_ubyte * capacity)()
        length = self.encode(values.ctypes.data_as(ctypes.POINTER(ctypes.c_uint16)),
                             count, output, capacity)
        if length < 0 or length % 4:
            raise RuntimeError('RVL encoding failed')
        result = CompressedImage()
        result.header = image.header
        result.format = '16UC1; compressedDepth rvl'
        # ROS compressedDepth ConfigHeader: INV_DEPTH=0, two float parameters;
        # quantization parameters are not used for integer depth. RVL follows
        # with little-endian width, height, then compressed words.
        result.data = array('B', struct.pack('<iffII', 0, 0.0, 0.0, width, height) +
                            ctypes.string_at(output, length))
        return result
