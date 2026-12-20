"""Проверка ядра CamMoves3D на Windows / Linux / macOS без 3D-программы:
сервер поднимается, маячок mDNS отвечает, поза телефона двигает камеру, шифрование PIN работает."""
import json
import os
import socket
import struct
import sys
import time

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, "core"))
os.environ["CAMMOVES_MDNS"] = "1"      # на Mac тоже проверяем свой маячок, а не dns-sd

from cammoves_core import Server, HostAdapter          # noqa: E402
from cammoves_core import crypto, usbmux, mdns         # noqa: E402
from cammoves_core.mathx import V                      # noqa: E402
from cammoves_core.server import local_ip              # noqa: E402

PORT = 9577
fails = []


def check(name, ok, info=""):
    print(("PASS " if ok else "FAIL ") + name + ((" — " + str(info)) if info else ""))
    if not ok:
        fails.append(name)


class FakeHost(HostAdapter):
    name = "CI"

    def __init__(self):
        self.pos = V(0, 0, 1.7)
        self.m = [[1, 0, 0], [0, 1, 0], [0, 0, 1]]
        self.moves = 0
        self.saved = {}

    def camera_world(self):
        return self.pos, self.m

    def set_camera_world(self, pos, m, lens=None):
        self.pos, self.m = pos, m
        self.moves += 1

    def write_take(self, name, frames):
        self.saved[name] = frames

    def takes(self):
        return sorted(self.saved)


print("platform:", sys.platform, "python:", sys.version.split()[0], "ip:", local_ip())

# 1. шифрование PIN
try:
    a, b = crypto.Box("4821"), crypto.Box("4821")
    msg = b"camera pose " * 20
    check("crypto round trip", b.open(a.seal(msg)) == msg)
    check("crypto wrong pin rejected", crypto.Box("0000").open(a.seal(msg)) is None)
except Exception as e:
    check("crypto", False, repr(e))

# 2. кабель: без iPhone просто не должно падать
try:
    devs = usbmux.list_usb_devices()
    check("usbmux list", True, "%d device(s)" % len(devs))
except OSError as e:
    check("usbmux list", True, "no Apple device service here (%s)" % type(e).__name__)
except Exception as e:
    check("usbmux list", False, repr(e))

# 3. сервер и маячок
host = FakeHost()
srv = Server(host, port=PORT)
srv.start()
time.sleep(1.0)
check("server running", srv.running)
check("mdns beacon started", isinstance(srv.bonjour, tuple) and srv.bonjour[0] == "mdns", repr(srv.bonjour)[:60])


def ask(dest):
    q = struct.pack(">HHHHHH", 0x1234, 0, 1, 0, 0, 0) + mdns._name("_phonecam._udp.local") + struct.pack(">HH", 12, 1)
    s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    s.settimeout(2.0)
    try:
        s.setsockopt(socket.IPPROTO_IP, socket.IP_MULTICAST_TTL, 1)
        s.sendto(q, dest)
        data, _ = s.recvfrom(9000)
        return data
    except Exception:
        return None
    finally:
        s.close()


got = None
for dest in ((mdns.MCAST, 5353), (local_ip(), 5353), ("127.0.0.1", 5353)):
    got = ask(dest)
    if got:
        print("mdns answered via", dest[0])
        break
check("mdns answers a query", bool(got))
if got:
    check("mdns answer has service name", b"CamMoves3D CI" in got and b"_phonecam" in got)
    check("mdns answer has port", struct.pack(">H", PORT) in got)
    check("mdns answer has ip", socket.inet_aton(local_ip()) in got)

# 4. телефон: позы по UDP двигают камеру, сервер отвечает статусом
phone = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
phone.settimeout(0.01)
status = None
t0 = time.time()
i = 0
while time.time() - t0 < 3.0:
    x = 0.01 * i
    m = [1, 0, 0, x,  0, 1, 0, 0,  0, 0, 1, 0,  0, 0, 0, 1]
    phone.sendto(json.dumps({"type": "pose", "m": m, "f": 35.0, "t": time.time(), "ok": True}).encode(), ("127.0.0.1", PORT))
    i += 1
    srv.tick()
    try:
        data, _ = phone.recvfrom(65535)
        if data[:1] == b"{":
            status = json.loads(data.decode())
    except Exception:
        pass
    time.sleep(1 / 60)
check("phone poses reach the camera", host.moves > 50, "%d moves" % host.moves)
check("camera actually moved", abs(host.pos.x) + abs(host.pos.y) + abs(host.pos.z - 1.7) > 0.05,
      "pos=(%.2f, %.2f, %.2f)" % (host.pos.x, host.pos.y, host.pos.z))
check("server sends status to phone", bool(status) and status.get("type") == "status", (status or {}).get("host"))
if status:
    check("status has net_warn flag", "net_warn" in status)

# 5. запись дубля
srv.cmd_q.append({"type": "cmd", "cmd": "rec", "on": True})
srv.tick()
check("status host name", (status or {}).get("host") == "CI")

srv.stop()
time.sleep(0.5)
check("server stopped", not srv.running)

print()
if fails:
    print("FAILED:", ", ".join(fails))
    sys.exit(1)
print("ALL OK")
