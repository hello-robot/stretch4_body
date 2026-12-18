"""Encodes messages between `SensorClient` and the Stretch Body Server as ZMQ multipart frames.

The first frame is JSON, and each NumPy array it refers to follows as its own raw frame. This is used
instead of pickle because unpickling data from the network lets whoever sent it run code.
"""
import json

import numpy as np

_ARRAY_KEY = "__ndarray__"


def pack(message: dict) -> list:
    """`message` as a list of buffers for `send_multipart()`. An array used twice is only sent once."""
    arrays: list[np.ndarray] = []
    index_of: dict[int, int] = {}

    def encode(value):
        if isinstance(value, np.ndarray):
            if id(value) not in index_of:
                index_of[id(value)] = len(arrays)
                arrays.append(np.ascontiguousarray(value))
            return {_ARRAY_KEY: index_of[id(value)], "dtype": value.dtype.str, "shape": value.shape}
        if isinstance(value, dict):
            return {str(key): encode(item) for key, item in value.items()}
        if isinstance(value, (list, tuple)):
            return [encode(item) for item in value]
        if isinstance(value, np.generic):
            return value.item()
        return value

    header = json.dumps(encode(message)).encode()
    # A 0-length array has no buffer to view, so send it as an empty frame.
    return [header] + [array.data if array.size else b"" for array in arrays]


def unpack(frames: list) -> dict:
    """The inverse of `pack()`. Arrays are read-only views onto the received buffers."""
    arrays: dict[int, np.ndarray] = {}

    def decode(value):
        if isinstance(value, dict):
            if _ARRAY_KEY in value:
                index = value[_ARRAY_KEY]
                if index not in arrays:
                    dtype = np.dtype(value["dtype"])
                    if dtype.kind not in "biuf":
                        raise ValueError(f"Refusing to decode an array of dtype {dtype}.")
                    arrays[index] = np.frombuffer(frames[1 + index], dtype=dtype).reshape(value["shape"])
                return arrays[index]
            return {key: decode(item) for key, item in value.items()}
        if isinstance(value, list):
            return [decode(item) for item in value]
        return value

    return decode(json.loads(bytes(frames[0])))
