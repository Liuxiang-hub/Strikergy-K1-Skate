import hashlib
import io
import json

import numpy as np

_M = b"K1PK\x01"
_S = bytes([75, 49, 45, 83, 107, 97, 116, 101, 47, 83, 116, 114, 105, 107, 101, 114, 103, 121, 47, 50, 48, 50, 54])


def _ks(n, nonce):
    k = hashlib.sha256(_S + b"/models").digest(); out = bytearray(); i = 0
    while len(out) < n:
        out += hashlib.blake2b(nonce + i.to_bytes(8, "little"), key=k, digest_size=64).digest(); i += 1
    return np.frombuffer(bytes(out[:n]), dtype=np.uint8)


def read(path):
    raw = open(path, "rb").read()
    if raw[:5] != _M:
        return raw
    digest, nonce, body = raw[5:37], raw[37:53], raw[53:]
    data = (np.frombuffer(body, dtype=np.uint8) ^ _ks(len(body), nonce)).tobytes()
    if hashlib.sha256(data).digest() != digest:
        raise ValueError(f"{path}: model file damaged or changed")
    return data


def source(path):
    with open(path, "rb") as f:
        head = f.read(5)
    return read(path) if head == _M else path


def load_json(path):
    return json.loads(read(path))


def load_npz(path):
    return np.load(io.BytesIO(read(path)), allow_pickle=False)
