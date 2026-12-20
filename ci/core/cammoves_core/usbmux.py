"""Связь с iPhone по кабелю через usbmuxd (как Xcode/peertalk).

Mac открывает TCP-туннель к порту приложения на телефоне. Поверх — пакеты с длиной (u32 BE).
"""
import plistlib
import socket
import struct
import sys

USBMUXD = "/var/run/usbmuxd"
WIN_PORT = 27015   # Windows: Apple Mobile Device Service (ставится с приложением «Устройства Apple» или iTunes)


def _open():
    if sys.platform == "win32":
        s = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
        s.settimeout(2.0)
        s.connect(("127.0.0.1", WIN_PORT))
        return s
    s = socket.socket(socket.AF_UNIX, socket.SOCK_STREAM)
    s.settimeout(2.0)
    s.connect(USBMUXD)
    return s


def _msg(sock, payload, tag=1):
    body = plistlib.dumps(payload)
    sock.sendall(struct.pack("<IIII", 16 + len(body), 1, 8, tag) + body)
    hdr = _recvn(sock, 16)
    length = struct.unpack("<IIII", hdr)[0]
    return plistlib.loads(_recvn(sock, length - 16))


def _recvn(sock, n, allow_timeout=False):
    buf = b""
    while len(buf) < n:
        try:
            chunk = sock.recv(n - len(buf))
        except socket.timeout:
            if allow_timeout and not buf:
                raise
            continue   # посреди кадра — дочитываем, иначе собьётся разметка
        if not chunk:
            raise ConnectionError("usbmuxd closed")
        buf += chunk
    return buf


def _base(kind):
    return {"MessageType": kind, "ClientVersionString": "phonecam", "ProgName": "phonecam"}


def list_usb_devices():
    s = _open()
    try:
        r = _msg(s, _base("ListDevices"))
    finally:
        s.close()
    out = []
    for d in r.get("DeviceList", []):
        props = d.get("Properties", {})
        if props.get("ConnectionType") == "USB":
            out.append(d.get("DeviceID"))
    return out


def connect(device_id, port):
    """Возвращает сокет-туннель к порту на телефоне или бросает исключение."""
    s = _open()
    p = _base("Connect")
    p["DeviceID"] = device_id
    p["PortNumber"] = ((port & 0xFF) << 8) | ((port >> 8) & 0xFF)  # сетевой порядок байт
    r = _msg(s, p)
    if r.get("Number", 1) != 0:
        s.close()
        raise ConnectionError("usbmuxd connect result %s" % r.get("Number"))
    s.settimeout(None)
    return s


def send_framed(sock, data):
    sock.sendall(struct.pack(">I", len(data)) + data)


def recv_framed(sock):
    n = struct.unpack(">I", _recvn(sock, 4, allow_timeout=True))[0]
    if n > 8_000_000:
        raise ConnectionError("bad frame size")
    return _recvn(sock, n)
