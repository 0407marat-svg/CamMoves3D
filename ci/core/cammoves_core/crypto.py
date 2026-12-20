"""Шифрование PhoneCam: AES-128-CTR + HMAC-SHA256.
AES: CommonCrypto на macOS, CNG (bcrypt.dll) на Windows, иначе — встроенная реализация на Python.

Формат пакета: b'PCE1' + iv(16) + шифротекст + тег(16), тег = HMAC(iv+шифротекст)[:16].
Ключ: PBKDF2-SHA256(PIN, "PhoneCam-v3", 20000) → 32 байта: 16 на шифр, 16 на подпись.
"""
import ctypes
import hashlib
import hmac
import os
import sys

try:
    import numpy as _np
except Exception:
    _np = None

MAGIC = b"PCE1"
SALT = b"PhoneCam-v3"
ITER = 20000

_cc = None


def _lib():
    global _cc
    if _cc is None:
        cc = ctypes.CDLL("/usr/lib/libSystem.B.dylib")
        f = cc.CCCryptorCreateWithMode
        f.argtypes = [ctypes.c_uint32, ctypes.c_uint32, ctypes.c_uint32, ctypes.c_uint32,
                      ctypes.c_char_p, ctypes.c_char_p, ctypes.c_size_t,
                      ctypes.c_void_p, ctypes.c_size_t, ctypes.c_int, ctypes.c_uint32,
                      ctypes.POINTER(ctypes.c_void_p)]
        f.restype = ctypes.c_int32
        u = cc.CCCryptorUpdate
        u.argtypes = [ctypes.c_void_p, ctypes.c_char_p, ctypes.c_size_t,
                      ctypes.c_void_p, ctypes.c_size_t, ctypes.POINTER(ctypes.c_size_t)]
        u.restype = ctypes.c_int32
        cc.CCCryptorRelease.argtypes = [ctypes.c_void_p]
        cc.CCCryptorRelease.restype = ctypes.c_int32
        _cc = cc
    return _cc


def _ctr_mac(key, iv, data):
    cc = _lib()
    ref = ctypes.c_void_p()
    # kCCEncrypt=0, kCCModeCTR=4, kCCAlgorithmAES=0, ccNoPadding=0, kCCModeOptionCTR_BE=2
    st = cc.CCCryptorCreateWithMode(0, 4, 0, 0, iv, key, len(key), None, 0, 0, 2, ctypes.byref(ref))
    if st != 0:
        raise RuntimeError("CCCryptorCreateWithMode: %d" % st)
    out = ctypes.create_string_buffer(len(data))
    moved = ctypes.c_size_t(0)
    st = cc.CCCryptorUpdate(ref, data, len(data), out, len(data), ctypes.byref(moved))
    cc.CCCryptorRelease(ref)
    if st != 0:
        raise RuntimeError("CCCryptorUpdate: %d" % st)
    return out.raw[:moved.value]



# ---------------------------------------------------------------- Windows: CNG, AES-ECB по блокам счётчика
_bc = None


def _bcrypt():
    global _bc
    if _bc is None:
        _bc = ctypes.WinDLL("bcrypt.dll")
    return _bc


def _ecb_win(key, blocks):
    bc = _bcrypt()
    alg = ctypes.c_void_p()
    hkey = ctypes.c_void_p()
    st = bc.BCryptOpenAlgorithmProvider(ctypes.byref(alg), ctypes.c_wchar_p("AES"), None, 0)
    if st != 0:
        raise RuntimeError("BCryptOpenAlgorithmProvider: %x" % (st & 0xffffffff))
    try:
        mode = ctypes.create_unicode_buffer("ChainingModeECB")
        st = bc.BCryptSetProperty(alg, ctypes.c_wchar_p("ChainingMode"), mode, ctypes.sizeof(mode), 0)
        if st != 0:
            raise RuntimeError("BCryptSetProperty: %x" % (st & 0xffffffff))
        kb = ctypes.create_string_buffer(key, len(key))
        st = bc.BCryptGenerateSymmetricKey(alg, ctypes.byref(hkey), None, 0, kb, len(key), 0)
        if st != 0:
            raise RuntimeError("BCryptGenerateSymmetricKey: %x" % (st & 0xffffffff))
        inp = ctypes.create_string_buffer(blocks, len(blocks))
        out = ctypes.create_string_buffer(len(blocks))
        res = ctypes.c_ulong(0)
        st = bc.BCryptEncrypt(hkey, inp, len(blocks), None, None, 0, out, len(blocks), ctypes.byref(res), 0)
        bc.BCryptDestroyKey(hkey)
        if st != 0:
            raise RuntimeError("BCryptEncrypt: %x" % (st & 0xffffffff))
        return out.raw[:res.value]
    finally:
        bc.BCryptCloseAlgorithmProvider(alg, 0)


# ---------------------------------------------------------------- запасной вариант: AES-128 на чистом Python
_SBOX = None


def _aes_tables():
    global _SBOX
    if _SBOX is None:
        sbox = [0] * 256
        p = q = 1
        while True:
            p = p ^ ((p << 1) & 0xff) ^ (0x1b if p & 0x80 else 0)
            q ^= q << 1
            q ^= q << 2
            q ^= q << 4
            q &= 0xff
            if q & 0x80:
                q ^= 0x09
            x = q ^ ((q << 1 | q >> 7) & 0xff) ^ ((q << 2 | q >> 6) & 0xff) ^ ((q << 3 | q >> 5) & 0xff) ^ ((q << 4 | q >> 4) & 0xff)
            sbox[p] = x ^ 0x63
            if p == 1:
                break
        sbox[0] = 0x63
        _SBOX = sbox
    return _SBOX


def _xt(a):
    return ((a << 1) ^ 0x1b) & 0xff if a & 0x80 else a << 1


def _expand(key):
    sb = _aes_tables()
    w = [list(key[i:i + 4]) for i in range(0, 16, 4)]
    rc = 1
    for i in range(4, 44):
        t = list(w[i - 1])
        if i % 4 == 0:
            t = [sb[t[1]] ^ rc, sb[t[2]], sb[t[3]], sb[t[0]]]
            rc = _xt(rc)
        w.append([w[i - 4][j] ^ t[j] for j in range(4)])
    return [sum(w[r * 4:r * 4 + 4], []) for r in range(11)]


def _enc_block(rk, b):
    sb = _aes_tables()
    s = [b[i] ^ rk[0][i] for i in range(16)]
    for r in range(1, 11):
        s = [sb[x] for x in s]
        s = [s[0], s[5], s[10], s[15], s[4], s[9], s[14], s[3], s[8], s[13], s[2], s[7], s[12], s[1], s[6], s[11]]
        if r < 10:
            m = []
            for c in range(4):
                a = s[c * 4:c * 4 + 4]
                t = a[0] ^ a[1] ^ a[2] ^ a[3]
                m += [a[0] ^ t ^ _xt(a[0] ^ a[1]), a[1] ^ t ^ _xt(a[1] ^ a[2]),
                      a[2] ^ t ^ _xt(a[2] ^ a[3]), a[3] ^ t ^ _xt(a[3] ^ a[0])]
            s = m
        s = [s[i] ^ rk[r][i] for i in range(16)]
    return bytes(s)


def _ecb_py(key, blocks):
    rk = _expand(key)
    return b"".join(_enc_block(rk, blocks[i:i + 16]) for i in range(0, len(blocks), 16))


def _counter_blocks(iv, n):
    c = int.from_bytes(iv, "big")
    return b"".join(((c + i) & ((1 << 128) - 1)).to_bytes(16, "big") for i in range(n))


def _xor(a, b):
    if _np is not None:
        return (_np.frombuffer(a, _np.uint8) ^ _np.frombuffer(b[:len(a)], _np.uint8)).tobytes()
    return bytes(x ^ y for x, y in zip(a, b))


def _ctr(key, iv, data):
    if not data:
        return b""
    if sys.platform == "darwin":
        return _ctr_mac(key, iv, data)
    blocks = _counter_blocks(iv, (len(data) + 15) // 16)
    ks = _ecb_win(key, blocks) if sys.platform == "win32" else _ecb_py(key, blocks)
    return _xor(data, ks)


class Box:
    def __init__(self, pin):
        k = hashlib.pbkdf2_hmac("sha256", pin.encode("utf-8"), SALT, ITER, 32)
        self.enc, self.mac = k[:16], k[16:]

    def seal(self, data):
        iv = os.urandom(16)
        ct = _ctr(self.enc, iv, data)
        tag = hmac.new(self.mac, iv + ct, hashlib.sha256).digest()[:16]
        return MAGIC + iv + ct + tag

    def open(self, pkt):
        if len(pkt) < 36 or pkt[:4] != MAGIC:
            return None
        iv, ct, tag = pkt[4:20], pkt[20:-16], pkt[-16:]
        good = hmac.new(self.mac, iv + ct, hashlib.sha256).digest()[:16]
        if not hmac.compare_digest(tag, good):
            return None
        return _ctr(self.enc, iv, ct)
