"""Маленький mDNS-маячок (Bonjour) без сторонних библиотек.

На Mac службу объявляет системная команда dns-sd. На Windows и Linux её нет, а пакета zeroconf
в Python программ (Blender, Maya, Cinema 4D, Unreal) тоже нет. Этот модуль сам отвечает на
запросы mDNS, и телефон находит компьютер так же, как на Mac: без IP-адресов и QR-кода.
"""
import socket
import struct
import threading
import time

MCAST = "224.0.0.251"
PORT = 5353
T_A, T_PTR, T_TXT, T_SRV, T_ANY = 1, 12, 16, 33, 255


def _name(n):
    out = b""
    for part in n.rstrip(".").split("."):
        b = part.encode("utf-8")[:63]
        out += bytes([len(b)]) + b
    return out + b"\x00"


def _read_name(data, off):
    labels, jumped, end = [], False, off
    for _ in range(64):
        if off >= len(data):
            break
        ln = data[off]
        if ln == 0:
            off += 1
            break
        if ln & 0xC0 == 0xC0:
            if off + 1 >= len(data):
                break
            ptr = ((ln & 0x3F) << 8) | data[off + 1]
            if not jumped:
                end = off + 2
            jumped, off = True, ptr
            continue
        labels.append(data[off + 1:off + 1 + ln].decode("utf-8", "replace"))
        off += 1 + ln
    if not jumped:
        end = off
    return ".".join(labels).lower(), end


def _rr(name, rtype, rclass, ttl, rdata):
    return _name(name) + struct.pack(">HHIH", rtype, rclass, ttl, len(rdata)) + rdata


class Responder:
    """Объявляет одну службу, например «CamMoves3D Maya PC._phonecam._udp.local», на нужном порту."""

    def __init__(self, instance, service, port, ip, host=None):
        self.service = service.rstrip(".") + ".local"                       # _phonecam._udp.local
        self.instance = "%s.%s" % (instance.replace(".", " "), self.service)
        h = (host or socket.gethostname().split(".")[0]).replace(" ", "-") or "pc"
        self.host = "%s-cm.local" % h                                       # своё имя: не спорим с Windows
        self.port = int(port)
        self.ip = ip
        self.sock = None
        self.running = False

    # ---- ответ
    def _packet(self, ttl_scale=1, qid=0, question=b"", qd=0):
        recs = [
            _rr(self.service, T_PTR, 1, 4500 * ttl_scale, _name(self.instance)),
            _rr(self.instance, T_SRV, 0x8001, 120 * ttl_scale, struct.pack(">HHH", 0, 0, self.port) + _name(self.host)),
            _rr(self.instance, T_TXT, 0x8001, 4500 * ttl_scale, b"\x00"),
            _rr(self.host, T_A, 0x8001, 120 * ttl_scale, socket.inet_aton(self.ip)),
            _rr("_services._dns-sd._udp.local", T_PTR, 1, 4500 * ttl_scale, _name(self.service)),
        ]
        return struct.pack(">HHHHHH", qid, 0x8400, qd, len(recs), 0, 0) + question + b"".join(recs)

    def _send(self, data, addr=(MCAST, PORT)):
        try:
            self.sock.sendto(data, addr)
        except OSError:
            pass

    def _wanted(self, data):
        """Есть ли в запросе вопрос про нашу службу. Возвращает (да/нет, нужен ли ответ напрямую)."""
        if len(data) < 12:
            return False, False
        qid, flags, qd = struct.unpack(">HHH", data[:6])
        if flags & 0x8000:            # это ответ, а не вопрос
            return False, False
        names = {self.service.lower(), self.instance.lower(), self.host.lower(), "_services._dns-sd._udp.local"}
        off, hit, unicast = 12, False, False
        for _ in range(qd):
            n, off = _read_name(data, off)
            if off + 4 > len(data):
                break
            qtype, qclass = struct.unpack(">HH", data[off:off + 4])
            off += 4
            if n in names and qtype in (T_A, T_PTR, T_TXT, T_SRV, T_ANY):
                hit = True
                unicast = unicast or bool(qclass & 0x8000)
        return hit, unicast

    def _loop(self):
        nxt, left = time.time(), 3          # объявить себя трижды при старте
        while self.running:
            now = time.time()
            if left and now >= nxt:
                self._send(self._packet())
                left -= 1
                nxt = now + 1.0
            try:
                data, addr = self.sock.recvfrom(9000)
            except socket.timeout:
                continue
            except OSError:
                break
            hit, unicast = self._wanted(data)
            if not hit:
                continue
            if addr[1] != PORT:                                   # «старый» одиночный запрос
                end = len(data)
                self._send(self._packet(qid=struct.unpack(">H", data[:2])[0], question=data[12:end],
                                        qd=struct.unpack(">H", data[4:6])[0]), addr)
                continue
            self._send(self._packet())
            if unicast:
                self._send(self._packet(), addr)

    def start(self):
        s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM, socket.IPPROTO_UDP)
        s.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        if hasattr(socket, "SO_REUSEPORT"):
            try:
                s.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEPORT, 1)
            except OSError:
                pass
        s.bind(("", PORT))
        try:
            s.setsockopt(socket.IPPROTO_IP, socket.IP_ADD_MEMBERSHIP,
                         socket.inet_aton(MCAST) + socket.inet_aton(self.ip))
        except OSError:
            s.setsockopt(socket.IPPROTO_IP, socket.IP_ADD_MEMBERSHIP,
                         socket.inet_aton(MCAST) + socket.inet_aton("0.0.0.0"))
        try:
            s.setsockopt(socket.IPPROTO_IP, socket.IP_MULTICAST_IF, socket.inet_aton(self.ip))
        except OSError:
            pass
        s.setsockopt(socket.IPPROTO_IP, socket.IP_MULTICAST_TTL, 255)
        s.settimeout(0.5)
        self.sock = s
        self.running = True
        threading.Thread(target=self._loop, daemon=True).start()
        return self

    def stop(self):
        if not self.running:
            return
        self.running = False
        try:
            self._send(self._packet(ttl_scale=0))      # «до свидания»: телефон сразу убирает компьютер из списка
        except Exception:
            pass
        try:
            self.sock.close()
        except Exception:
            pass
