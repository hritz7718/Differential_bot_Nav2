#!/usr/bin/env python3
"""sensor_msgs/Image <-> NumPy without cv_bridge.

cv_bridge in ROS Jazzy is compiled against NumPy 1.x and fails to import in a
virtual environment that has NumPy 2 (the usual state of a PyTorch/YOLO venv).
These helpers cover the encodings the detectors use and work with either.
"""

import numpy as np

_LAYOUT = {  # encoding -> (dtype, channels)
    'bgr8': (np.uint8, 3), 'rgb8': (np.uint8, 3),
    'bgra8': (np.uint8, 4), 'rgba8': (np.uint8, 4),
    'mono8': (np.uint8, 1), '8UC1': (np.uint8, 1),
    '16UC1': (np.uint16, 1), '32FC1': (np.float32, 1),
}


def image_to_numpy(msg):
    """Decode an Image to an array of shape (h, w) or (h, w, channels), native encoding."""
    if msg.encoding not in _LAYOUT:
        raise ValueError(f'Unsupported image encoding: {msg.encoding}')
    if msg.is_bigendian:
        raise ValueError('Big-endian images are not supported')
    dtype, channels = _LAYOUT[msg.encoding]
    row_bytes = msg.width * channels * np.dtype(dtype).itemsize
    if msg.step < row_bytes:
        raise ValueError('Image step is smaller than one row')
    raw = np.frombuffer(msg.data, dtype=np.uint8)
    if raw.size < msg.step * msg.height:
        raise ValueError('Image data is shorter than height * step')
    rows = raw[:msg.step * msg.height].reshape(msg.height, msg.step)[:, :row_bytes]
    array = np.ascontiguousarray(rows).view(dtype).reshape(msg.height, msg.width, channels)
    return array[:, :, 0] if channels == 1 else array


def to_bgr(msg):
    """Decode a colour or mono Image to a contiguous uint8 BGR array."""
    array = image_to_numpy(msg)
    if msg.encoding in ('bgr8',):
        return array
    if msg.encoding == 'rgb8':
        return np.ascontiguousarray(array[:, :, ::-1])
    if msg.encoding == 'bgra8':
        return np.ascontiguousarray(array[:, :, :3])
    if msg.encoding == 'rgba8':
        return np.ascontiguousarray(array[:, :, 2::-1])
    if msg.encoding in ('mono8', '8UC1'):
        return np.ascontiguousarray(np.repeat(array[:, :, None], 3, axis=2))
    raise ValueError(f'Cannot convert {msg.encoding} to BGR')


def depth_to_meters(msg):
    """Decode a depth Image (16UC1 millimetres or 32FC1 metres) to float32 metres."""
    if msg.encoding == '16UC1':
        return image_to_numpy(msg).astype(np.float32) * 0.001
    if msg.encoding == '32FC1':
        return image_to_numpy(msg).astype(np.float32)
    raise ValueError(f'Unsupported depth encoding: {msg.encoding}')


def bgr_to_image(array, header):
    """Encode a contiguous uint8 (h, w, 3) BGR array as an Image with the given header."""
    from sensor_msgs.msg import Image
    array = np.ascontiguousarray(array, dtype=np.uint8)
    if array.ndim != 3 or array.shape[2] != 3:
        raise ValueError('Expected an (h, w, 3) BGR array')
    msg = Image()
    msg.header = header
    msg.height, msg.width = int(array.shape[0]), int(array.shape[1])
    msg.encoding = 'bgr8'
    msg.is_bigendian = 0
    msg.step = msg.width * 3
    msg.data = array.tobytes()
    return msg
