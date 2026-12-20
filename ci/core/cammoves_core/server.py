import collections
import json
import math
import os
import socket
import struct
import subprocess
import sys
import threading
import time

from . import crypto, usbmux
from .features import FeaturesMixin
from .mathx import V, Q, m_mul, m_vec, m_to_q, euler_xyz_to_m, m_to_euler_xyz, heading, wrap, rot_x, rot_z

VERSION = "0.5.0"
DEFAULT_PORT = 9500
USB_PORT = 9600
SERVICE_TYPE = "_phonecam._udp"
IMG_MAGIC = b"PCIM"
CHUNK_UDP = 1100
CHUNK_USB = 60000
AR_TO_N = rot_x(math.radians(90.0))   # ARKit (Y вверх) → ядро (Z вверх)

PRESETS = {
    "raw": (0.0, 0.0, 1.0, False, False, False),
    "handheld": (0.15, 0.15, 1.0, False, False, False),
    "dolly": (0.7, 0.7, 0.8, True, True, False),
    "crane": (0.6, 0.6, 0.8, True, False, False),
    "cinematic": (0.75, 0.75, 0.8, True, False, False),
    "tripod": (0.5, 0.0, 1.0, True, False, True),
}


def local_ip():
    s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    try:
        s.connect(("10.255.255.255", 1))
        return s.getsockname()[0]
    except Exception:
        return "127.0.0.1"
    finally:
        s.close()


def _m4(vals):
    return [vals[0:4], vals[4:8], vals[8:12]]


class Server(FeaturesMixin):
    """Запускается из программы; host.tick() вызывать с главного потока ~60–120 раз в секунду."""

    def __init__(self, host, port=DEFAULT_PORT, pin=""):
        self.h = host
        self.port = int(port)
        self.pin = pin or ""
        self.box = crypto.Box(self.pin) if self.pin else None
        self.running = False
        self.udp = None
        self.addr = None
        self.tcp = None
        self.tcp_lock = threading.Lock()
        self.pose_q = collections.deque(maxlen=4000)
        self.cmd_q = collections.deque(maxlen=500)
        self.send_q = collections.deque(maxlen=4)
        self.send_cv = threading.Condition()
        self.bonjour = None
        self.authed = False
        self.last_packet = 0.0
        self.last_need_pin = 0.0
        self.route = ""
        # настройки (телефон присылает «set»)
        self.scale = 1.0
        self.smoothing = 0.15
        self.pos_smoothing = 0.15
        self.sensitivity = 1.0
        self.lock_roll = False
        self.lock_height = False
        self.lock_position = False
        self.preset = "handheld"
        self.stream = True
        self.stream_fps = 30
        self.stream_width = 640
        self.joy_rot_speed = 60.0
        self.joy_move_speed = 2.0
        self.joy_height_speed = 2.0
        # состояние позы
        self._reset_pose()
        self.holds = 0
        self.track_ok = True
        self.prev_ploc = None
        self.prev_t = None
        self.home = None
        self.joy = {}
        self.joy_t = 0.0
        # запись
        self.recording = False
        self.rec_loop = False
        self.samples = []
        self.take = 0
        self.toast = ""
        self.rec_prev_frame = None
        # своя шкала времени (если в программе её нет)
        self.v_frame = 0
        self.v_start = 0
        self.v_end = 240
        self.v_fps = 30.0
        self.v_playing = False
        self.v_t0 = 0.0
        # картинка
        self.frame_id = 0
        self.last_frame = 0.0
        self.last_status = 0.0
        self.last_tick = 0.0
        self.fps_meas = 0.0
        self._fps_n = 0
        self._fps_t = time.time()
        self.jpeg_q = 70
        self._feat_init()

    # ------------------------------------------------------------ запуск / остановка
    def start(self):
        if self.running:
            return
        self.running = True
        s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        s.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        s.bind(("0.0.0.0", self.port))
        s.settimeout(0.5)
        self.udp = s
        for fn in (self._udp_loop, self._usb_loop, self._send_loop):
            threading.Thread(target=fn, daemon=True).start()
        self._bonjour_start()
        self.h.log("started on %s:%d" % (local_ip(), self.port))

    def stop(self):
        self.running = False
        self._bonjour_stop()
        for s in (self.udp, self.tcp):
            try:
                if s:
                    s.close()
            except Exception:
                pass
        self.udp = self.tcp = None
        with self.send_cv:
            self.send_cv.notify_all()

    def set_pin(self, pin):
        self.pin = pin or ""
        self.box = crypto.Box(self.pin) if self.pin else None
        self.authed = False

    def qr_payload(self):
        q = "phonecam://connect?h=%s&p=%d&n=%s" % (local_ip(), self.port, socket.gethostname().split(".")[0])
        if self.pin:
            q += "&k=%s" % self.pin
        return q

    @property
    def phone_alive(self):
        return time.time() - self.last_packet < 1.0

    # ------------------------------------------------------------ сеть
    def _bonjour_start(self):
        name = "CamMoves3D %s %s" % (self.h.name, socket.gethostname().split(".")[0])
        if sys.platform == "darwin" and not os.environ.get("CAMMOVES_MDNS"):
            try:
                # dns-sd живёт, пока жива программа: если её закроют аварийно, объявление тоже исчезнет
                guard = ('dns-sd -R "$1" "$2" local "$3" >/dev/null 2>&1 & D=$!; trap "kill $D" TERM; '
                         'while kill -0 "$4" 2>/dev/null && kill -0 $D 2>/dev/null; do sleep 2; done; kill $D 2>/dev/null')
                self.bonjour = subprocess.Popen(["/bin/sh", "-c", guard, "cammoves-bonjour", name, SERVICE_TYPE,
                                                 str(self.port), str(os.getpid())],
                                                stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL,
                                                start_new_session=True)
            except Exception as e:
                self.h.log("bonjour:", e)
            return
        try:   # Windows / Linux: свой маячок mDNS, без Bonjour от Apple и без сторонних пакетов
            from . import mdns
            self.bonjour = ("mdns", mdns.Responder(name, SERVICE_TYPE, self.port, local_ip()).start())
        except Exception as e:
            self.h.log("mdns:", e)   # без маячка телефон подключится по QR или IP

    def _bonjour_stop(self):
        b = self.bonjour
        self.bonjour = None
        try:
            if isinstance(b, tuple):
                b[1].stop()
            elif b is not None:
                try:
                    import signal
                    os.killpg(b.pid, signal.SIGTERM)   # убить и sh, и dns-sd
                except Exception:
                    b.terminate()
        except Exception:
            pass

    def _out(self, data):
        if self.box is not None:
            try:
                data = self.box.seal(data)
            except Exception:
                return
        tcp = self.tcp
        if tcp is not None:
            try:
                with self.tcp_lock:
                    usbmux.send_framed(tcp, data)
                return
            except OSError:
                self.tcp = None
        if self.udp is not None and self.addr is not None:
            try:
                self.udp.sendto(data, self.addr)
            except OSError:
                pass

    def out_json(self, obj):
        self._out(json.dumps(obj, ensure_ascii=False).encode("utf-8"))

    def _ingest(self, data, route, addr=None):
        if self.box is not None:
            plain = self.box.open(data)
            if plain is None:
                now = time.time()
                if now - self.last_need_pin > 0.5:
                    self.last_need_pin = now
                    msg = json.dumps({"type": "status", "auth": False, "need_pin": True}).encode()
                    try:
                        if route == "udp" and addr is not None:
                            self.udp.sendto(msg, addr)
                        elif self.tcp is not None:
                            with self.tcp_lock:
                                usbmux.send_framed(self.tcp, msg)
                    except OSError:
                        pass
                self.authed = False
                return
            data = plain
        try:
            msg = json.loads(data.decode("utf-8"))
        except Exception:
            return
        if route == "udp":
            self.addr = addr
        self.route = "кабель" if self.tcp is not None else "Wi-Fi"
        self.authed = True
        self.last_packet = time.time()
        t = msg.get("type")
        if t == "pose":
            self.pose_q.append(msg)
            self._net_mark(route)
        elif t == "joy":
            self.joy = msg
            self.joy_t = time.time()
        elif t == "cmd":
            self.cmd_q.append(msg)

    # ---- провалы связи: позы с телефона идут 60 раз/с; пауза >80 мс — Wi-Fi задержал или потерял пакеты
    # (часто виноват AirDrop на Mac). 3+ провала за 10 с — телефон показывает подсказку.
    def _net_mark(self, route):
        now = time.time()
        lp = getattr(self, "_net_last", 0.0)
        self._net_last = now
        if route == "usb":
            return
        if lp and 0.08 < now - lp < 3.0:
            g = getattr(self, "_net_gaps", None)
            if g is None:
                g = self._net_gaps = []
            g.append(now)

    def _net_warn(self):
        g = getattr(self, "_net_gaps", None)
        if not g:
            return False
        now = time.time()
        g[:] = [x for x in g if now - x < 10.0]
        return len(g) >= 3 and self.tcp is None

    def _udp_loop(self):
        sock = self.udp
        while self.running and self.udp is sock:
            try:
                data, addr = sock.recvfrom(65535)
            except socket.timeout:
                continue
            except OSError:
                break
            self._ingest(data, "udp", addr)

    def _usb_loop(self):
        backoff = 0.0
        while self.running:
            # кабель «дребезжит» (iPhone на лимите зарядки 80% то берёт, то бросает питание и рвёт USB):
            # не дёргаемся туда-сюда, а на время остаёмся на Wi-Fi
            if time.time() < getattr(self, "_usb_retry_at", 0.0):
                time.sleep(1.0)
                continue
            try:
                devs = usbmux.list_usb_devices()
            except Exception:
                devs = []
            tcp = None
            for d in devs:
                try:
                    tcp = usbmux.connect(d, USB_PORT)
                    break
                except Exception:
                    tcp = None
            if tcp is None:
                time.sleep(1.5)
                continue
            self.tcp = tcp
            self.usb_dev = d
            t_conn = time.time()
            try:
                usbmux.send_framed(tcp, b'{"type":"hello_usb"}')
                tcp.settimeout(1.0)
                while self.running and self.tcp is tcp:
                    try:
                        self._ingest(usbmux.recv_framed(tcp), "usb")
                    except socket.timeout:
                        continue
            except Exception:
                pass
            self.tcp = None
            try:
                tcp.close()
            except Exception:
                pass
            if self.running and time.time() - t_conn < 15.0:
                backoff = min(60.0, max(5.0, backoff * 2))
                self._usb_retry_at = time.time() + backoff
                self.h.log("USB unstable, staying on Wi-Fi for %ds" % backoff)
            else:
                backoff = 0.0
            time.sleep(0.5)

    def _send_loop(self):
        while self.running:
            with self.send_cv:
                while not self.send_q and self.running:
                    self.send_cv.wait(0.5)
                img = self.send_q.pop() if self.send_q else None
                self.send_q.clear()
            if img:
                self._send_image(img)

    def _send_image(self, jpeg):
        self.frame_id = (self.frame_id + 1) & 0xFFFFFFFF
        size = CHUNK_USB if self.tcp is not None else CHUNK_UDP
        cnt = (len(jpeg) + size - 1) // size
        if cnt > 400:
            return
        for i in range(cnt):
            self._out(IMG_MAGIC + struct.pack(">IHH", self.frame_id, i, cnt) + jpeg[i * size:(i + 1) * size])
        self._fps_n += 1
        now = time.time()
        if now - self._fps_t >= 1.0:
            self.fps_meas = self._fps_n / (now - self._fps_t)
            self._fps_n, self._fps_t = 0, now

    # ------------------------------------------------------------ время
    def frame(self):
        return self.h.frame() if self.h.native_timeline else self.v_frame

    def _start(self):
        return self.h.start() if self.h.native_timeline else self.v_start

    def _end(self):
        return self.h.end() if self.h.native_timeline else self.v_end

    def _fps(self):
        return self.h.fps() if self.h.native_timeline else self.v_fps

    def playing(self):
        return self.h.playing() if self.h.native_timeline else self.v_playing

    def play(self, on):
        if self.h.native_timeline:
            self.h.play(on)
        else:
            self.v_playing = bool(on)
            self.v_t0 = time.time() - (self.v_frame - self.v_start) / self.v_fps

    def set_frame(self, f):
        if self.h.native_timeline:
            self.h.set_frame(f)
        else:
            self.v_frame = int(f)
            self.v_t0 = time.time() - (self.v_frame - self.v_start) / self.v_fps
            if hasattr(self.h, "on_virtual_frame"):
                self.h.on_virtual_frame(self.v_frame)

    def _virtual_tick(self):
        if self.h.native_timeline or not self.v_playing:
            return
        f = self.v_start + int((time.time() - self.v_t0) * self.v_fps)
        if f > self.v_end:
            f = self.v_start
            self.v_t0 = time.time()
        self.v_frame = f
        if hasattr(self.h, "on_virtual_frame"):
            self.h.on_virtual_frame(f)

    # ------------------------------------------------------------ поза
    def _reset_pose(self):
        self.recenter = True
        self.yaw_fix = None
        self.base_loc = None
        self.origin_loc = None
        self.yaw0 = self.yaw_prev_raw = self.yaw_acc = 0.0
        self.joy_pos = V()
        self.joy_yaw = 0.0
        self.joy_tilt = 0.0
        self.smooth_loc = None
        self.smooth_rot = None
        self.last_apply = 0.0

    def _recenter_now(self, ploc, prot_m):
        bl, br = self.h.camera_world()
        self.base_loc = bl
        yaw = heading(br) - heading(prot_m)
        self.yaw_fix = rot_z(yaw)
        self.origin_loc = ploc.copy()
        ex, ey, ez = m_to_euler_xyz(m_mul(self.yaw_fix, prot_m))
        self.yaw0 = self.yaw_prev_raw = self.yaw_acc = ez
        self.joy_pos = V()
        self.joy_yaw = 0.0
        self.joy_tilt = 0.0
        if self.home is None:
            self.home = (bl, br)
        self.recenter = False
        self.smooth_loc = self.smooth_rot = None

    def _apply_pose(self, msg):
        vals = msg.get("m")
        if not vals or len(vals) != 16:
            return
        if not msg.get("ok", True):
            if self.track_ok:
                self.holds += 1
            self.track_ok = False
            return
        r = _m4(vals)
        rot_ar = [row[0:3] for row in r]
        pos_ar = V(r[0][3], r[1][3], r[2][3])
        ploc = m_vec(AR_TO_N, pos_ar)
        prot = m_mul(AR_TO_N, rot_ar)
        t = msg.get("t")
        if not self.track_ok:
            self.track_ok = True
            self.recenter = True
        elif self.prev_ploc is not None and t is not None and self.prev_t is not None:
            dtp = float(t) - self.prev_t
            if 0 < dtp < 0.2 and (ploc - self.prev_ploc).length() > 0.35:
                self.recenter = True
                self.holds += 1
        self.prev_ploc = ploc.copy()
        self.prev_t = float(t) if t is not None else None
        if self.recenter or self.yaw_fix is None:
            self._recenter_now(ploc, prot)

        ex, ey, ez = m_to_euler_xyz(m_mul(self.yaw_fix, prot))
        d = wrap(ez - self.yaw_prev_raw)
        self.yaw_prev_raw = ez
        self.yaw_acc += d
        k = self.sensitivity
        tilt = math.radians(90) + (ex - math.radians(90)) * k + self.joy_tilt
        roll = 0.0 if self.lock_roll else ey * k
        yaw = self.yaw0 + (self.yaw_acc - self.yaw0) * k + self.joy_yaw
        tilt = min(max(tilt, 0.001), math.pi - 0.001)
        rot = m_to_q(euler_xyz_to_m(tilt, roll, yaw))
        if self.lock_position:
            dpos = V()
        else:
            dpos = m_vec(self.yaw_fix, ploc - self.origin_loc) * self.scale
            if self.lock_height:
                dpos.z = 0.0
        loc = self.base_loc + dpos + self.joy_pos
        f0 = msg.get("f")
        loc, rot = self.feat_pose(loc, rot, max(1.0, float(f0)) if f0 else None, ey * k)

        now = time.time()
        tt = float(t) if t is not None else now
        dt = min(0.1, max(0.001, tt - self.last_apply)) if self.last_apply else 1 / 60
        self.last_apply = tt
        if self.smooth_rot is None:
            sr, sl = rot, loc
        else:
            ar = 1.0 - (min(0.95, self.smoothing) * 0.9) ** (dt * 60.0)
            al = 1.0 - (min(0.95, self.pos_smoothing) * 0.9) ** (dt * 60.0)
            sr = self.smooth_rot.slerp(rot, ar)
            sl = self.smooth_loc.lerp(loc, al)
        self.smooth_rot, self.smooth_loc = sr, sl
        f = msg.get("f")
        lens = max(1.0, float(f)) if f else None
        self.h.set_camera_world(sl, sr.to_m(), lens)
        if self.recording:
            self.samples.append((tt, sl.copy(), sr, lens if lens else self.h.lens()))

    def _integrate_joy(self, dt):
        j = self.joy
        if not j or time.time() - self.joy_t > 0.3:
            return
        if self.feat_joy(j, dt):
            return
        rs = math.radians(self.joy_rot_speed)
        self.joy_yaw += -float(j.get("pan", 0.0)) * rs * dt
        self.joy_tilt += float(j.get("tilt", 0.0)) * rs * dt
        try:
            _, m = self.h.camera_world()
        except Exception:
            return
        h = heading(m)
        fwd = V(math.cos(h), math.sin(h), 0)
        right = V(math.sin(h), -math.cos(h), 0)
        v = right * float(j.get("truck", 0.0)) + fwd * float(j.get("dolly", 0.0))
        # скорость джойстика своя (м/с), не умножается на «ход ×» — иначе при ×10 камера улетает за секунды
        self.joy_pos = self.joy_pos + v * (self.joy_move_speed * dt) \
            + V(0, 0, 1) * (float(j.get("boom", 0.0)) * self.joy_height_speed * dt)

    def level(self):
        pos, m = self.h.camera_world()
        yaw = heading(m)
        self.h.set_camera_world(pos, euler_xyz_to_m(math.radians(90), 0.0, yaw - math.radians(90)), None)
        self.recenter = True

    # ------------------------------------------------------------ запись
    def _start_rec(self, from_current=False, loop=False):
        names = self.h.takes()
        nums = [int(n[-2:]) for n in names if n[-2:].isdigit()]
        self.take = max([0] + nums) + 1
        self.rec_from = self.frame() if from_current else self._start()
        self.rec_loop = loop
        self.h.select_take("")
        self.set_frame(self.rec_from)
        self.samples = []
        self.recording = True
        self.rec_prev_frame = None
        self.play(True)

    def _stop_rec(self, auto=False):
        if not self.recording:
            return
        self.recording = False
        smp = self.samples
        self.samples = []
        if len(smp) >= 2:
            fps = self._fps()
            t0 = smp[0][0]
            last = min(self._end(), self.rec_from + int((smp[-1][0] - t0) * fps))
            frames = []
            j = 0
            for fr in range(self.rec_from, last + 1):
                t = t0 + (fr - self.rec_from) / fps
                while j < len(smp) - 2 and smp[j + 1][0] < t:
                    j += 1
                a, b = smp[j], smp[j + 1]
                span = b[0] - a[0]
                k = 0.0 if span <= 0 else min(1.0, max(0.0, (t - a[0]) / span))
                frames.append((fr, a[1].lerp(b[1], k), a[2].slerp(b[2], k).to_m(), a[3] + (b[3] - a[3]) * k))
            name = "CamMoves_Take_%02d" % self.take
            try:
                self.h.write_take(name, frames)
                self.toast = name
                if self.ghost_on:
                    try:
                        self._ghost_build(name)
                    except Exception as e:
                        self.h.log("ghost:", e)
            except Exception as e:
                self.h.log("write take:", e)
        if auto and self.rec_loop:
            self._start_rec(False, True)
        else:
            self.play(False)

    def _rec_check(self):
        if not self.recording:
            return
        fr = self.frame()
        prev = self.rec_prev_frame
        if prev is not None and fr < prev:
            self._stop_rec(auto=True)
            return
        self.rec_prev_frame = fr
        if fr >= self._end():
            self._stop_rec(auto=True)

    # ------------------------------------------------------------ команды
    def _cmd(self, msg):
        c = msg.get("cmd")
        h = self.h
        if c == "rec_start":
            self._start_rec(bool(msg.get("from_current")), bool(msg.get("loop")))
        elif c == "rec_stop":
            self.rec_loop = False
            self._stop_rec()
        elif c == "play":
            self.play(True)
        elif c == "stop":
            self.rec_loop = False
            self._stop_rec()
            self.play(False)
        elif c == "to_start":
            self.play(False)
            self.set_frame(self._start())
        elif c == "recenter":
            self.recenter = True
        elif c == "level":
            self.level()
        elif c == "next_camera":
            cams = h.cameras()
            if cams:
                cur = h.camera_name()
                i = cams.index(cur) if cur in cams else -1
                h.select_camera(cams[(i + 1) % len(cams)])
                self.home = None
                self.recenter = True
        elif c == "new_camera":
            h.new_camera()
            self.home = None
            self.recenter = True
        elif c in ("revert", "go_home"):
            if self.home:
                h.set_camera_world(self.home[0], self.home[1], None)
                self.recenter = True   # сбросить смещение джойстиков и привязку к телефону
            self.recenter = True
        elif c == "set_home":
            self.home = h.camera_world()
        elif c == "set":
            for key in ("scale", "smoothing", "pos_smoothing", "sensitivity"):
                if key in msg:
                    try:
                        setattr(self, key, float(msg[key]))
                    except Exception:
                        pass
            if "stream" in msg:
                self.stream = bool(msg["stream"])
            if "stream_fps" in msg:
                self.stream_fps = max(2, min(60, int(msg["stream_fps"])))
            if "stream_width" in msg:
                self.stream_width = max(240, min(1280, int(msg["stream_width"])))
            if "joy_rot_speed" in msg:
                self.joy_rot_speed = float(msg["joy_rot_speed"])
            if "joy_move_speed" in msg:
                self.joy_move_speed = float(msg["joy_move_speed"])
            if "joy_height_speed" in msg:
                self.joy_height_speed = float(msg["joy_height_speed"])
        elif c == "set_aspect":
            # формат кадра с телефона (9:16, 16:9, 4:5, 1:1) — программа меняет разрешение кадра
            try:
                if hasattr(h, "set_aspect"):
                    h.set_aspect(int(msg.get("w", 1920)), int(msg.get("h", 1080)))
            except Exception as e:
                print("CamMoves3D aspect:", e)
        elif c == "preset":
            v = PRESETS.get(str(msg.get("name", "")))
            if v:
                (self.smoothing, self.pos_smoothing, self.sensitivity,
                 self.lock_roll, self.lock_height, self.lock_position) = v
                self.preset = str(msg.get("name"))
                self.recenter = True
        elif c == "take_select":
            h.select_take(str(msg.get("name", "")))
        elif c == "take_delete":
            h.delete_take(str(msg.get("name", "")))
        elif c == "take_rename":
            h.rename_take(str(msg.get("name", "")), str(msg.get("new", "")))
        elif self.feat_cmd(c, msg):
            pass
        else:
            if hasattr(h, "extra_cmd"):
                h.extra_cmd(msg)

    def _status(self):
        h = self.h
        return self.feat_status({
            "type": "status", "auth": True, "host": h.name,
            "frame": self.frame(), "start": self._start(), "end": self._end(), "fps": self._fps(),
            "playing": self.playing(), "rec": self.recording, "take": self.take, "loop": self.rec_loop,
            "cam": h.camera_name(), "lens": h.lens(), "cams": h.cameras(), "markers": [],
            "dolly": False, "stream": self.stream, "stream_fps_real": round(self.fps_meas, 1),
            "customs": [], "buttons": [], "takes": h.takes(), "active_take": h.active_take(),
            "new_take": self.toast, "aspect": h.aspect(), "route": self.route, "holds": self.holds, "net_warn": self._net_warn(),
            "orbit": False, "objects": [], "render_state": "", "rendering": False,
            "preset": self.preset, "free_view": False,
        })

    # ------------------------------------------------------------ главный такт
    def _frame_due(self, now, dt):
        """Расписание кадров для телефона. Нельзя ждать «прошло ≥ 1/fps»: если программа тикает
        чуть чаще цели (30 мс при цели 33 мс), кадр уходил бы через такт — вдвое реже.
        Кадр отдаём, если до срока осталось меньше половины такта; срок сдвигаем на период."""
        period = 1.0 / max(1, self.stream_fps)
        nxt = getattr(self, "_next_frame", 0.0)
        if now < nxt - 0.5 * dt:
            return False
        self._next_frame = max(nxt + period, now - 0.5 * period)
        self.last_frame = now
        return True

    def tick(self):
        """Вызывать с главного потока программы."""
        if not self.running:
            return
        while self.cmd_q:
            try:
                self._cmd(self.cmd_q.popleft())
            except Exception as e:
                self.h.log("cmd:", e)
        now = time.time()
        dt = min(0.1, now - self.last_tick) if self.last_tick else 0.0
        self.last_tick = now
        self._virtual_tick()
        if self.h.native_timeline and hasattr(self.h, "rt_tick"):
            self.h.rt_tick()
        if self.rendering and self.rjob is not None:
            self.pose_q.clear()
            try:
                self._render_step()
            except Exception as e:
                self.h.log("render:", e)
                self.rjob = None
                self.rendering = False
                self.render_state = "error: %s" % e
            if self.authed and now - self.last_status > 0.1:
                self.last_status = now
                self.out_json(self._status())
            return
        self._autofocus_tick(now)
        self._integrate_joy(dt)
        n = 0
        while self.pose_q:
            msg = self.pose_q.popleft()
            n += 1
            if not self.recording and self.pose_q and n < 400 and msg.get("ok", True):
                continue
            try:
                self._apply_pose(msg)
            except Exception as e:
                self.h.log("pose:", e)
        self._rec_check()
        if self.authed and self.stream and self.phone_alive and self._frame_due(now, dt):
            img_b = None
            try:
                if self.compare and self.cmp_frames:
                    img, img_b = self._grab_compare()
                else:
                    img = self.h.grab_jpeg(self.stream_width)
            except Exception as e:
                img = None
                self.h.log("grab:", e)
            if img:
                with self.send_cv:
                    self.send_q.append(img)
                    self.send_cv.notify()
                if img_b:
                    self.send_image_b(img_b)
        if self.authed and now - self.last_status > 0.1:
            self.last_status = now
            self.out_json(self._status())
