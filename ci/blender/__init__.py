"""CamMoves3D — виртуальная камера: iPhone (ARKit) управляет камерой Blender.

Сеть и сжатие картинки работают в фоновых потоках; в главном потоке Blender —
только применение позы, отрисовка вида камеры и статус.
"""
import bpy
import bpy.utils.previews
import gpu
import socket
import struct
import json
import math
import time
import os
import threading
import sys
import collections
import subprocess
import tempfile
import numpy as np
from mathutils import Matrix, Vector, Euler

from . import crypto
from . import usbmux

try:
    from PIL import Image as PILImage
    import io as _io
    HAVE_PIL = True
except Exception:
    HAVE_PIL = False

DEFAULT_PORT = 9500
USB_PORT = 9600
SERVICE_TYPE = "_phonecam._udp"
AR_TO_BL = Matrix.Rotation(math.radians(90.0), 4, 'X')
JPEG_TMP = os.path.join(tempfile.gettempdir(), "phonecam_stream.jpg")
IMG_MAGIC = b"PCIM"
CHUNK_UDP = 1100     # без IP-фрагментации по Wi-Fi
CHUNK_USB = 60000
FILE_PORT = 9601     # передача файлов (рендеры) по TCP: Wi-Fi напрямую или через кабель
TMP = tempfile.gettempdir()

_st = {
    "ghost_on": False, "ghost_name": "", "compare": False, "compare_a": "", "compare_b": "", "toast": "",
    "running": False, "udp": None, "addr": None, "tcp": None, "tcp_lock": threading.Lock(),
    "box": None, "box_pin": "", "authed": False, "last_need_pin": 0.0,
    "pose_q": collections.deque(maxlen=4000), "cmd_q": collections.deque(maxlen=500),
    "threads": [], "route": "",
    "recenter": True, "origin_loc": None, "base_loc": None, "yaw_fix": None,
    "home": None, "yaw0": 0.0, "yaw_prev_raw": 0.0, "yaw_acc": 0.0,
    "smooth_loc": None, "smooth_rot": None, "last_apply": 0.0,
    "prev_ploc": None, "prev_t": None, "track_ok": True, "holds": 0,
    "last_packet": 0.0, "last_status": 0.0, "last_view_fix": 0.0, "packets": 0,
    "recording": False, "rec_prev_frame": None, "stop_playback": False, "restart_rec": False,
    "rec_from": 1, "rec_loop": False, "take": 0, "samples": [], "sync_prev": None,
    "joy": {}, "joy_t": 0.0, "joy_yaw": 0.0, "joy_tilt": 0.0,
    "joy_pos": Vector((0.0, 0.0, 0.0)), "last_tick": 0.0,
    "joy_rot_speed": 60.0, "joy_move_speed": 2.0, "joy_height_speed": 2.0,
    "dolly": False, "dolly_f0": 35.0, "dolly_d0": 5.0,
    "orbit": False, "orbit_target": "", "orbit_r": 5.0, "orbit_az": 0.0, "orbit_el": 0.0,
    "bonjour": None,
    "off": [None, None], "off_size": (0, 0), "off_i": 0, "off_ready": [False, False],
    "last_frame": 0.0, "frame_id": 0, "frames_sent": 0, "jpeg_q": 70,
    "enc_cv": threading.Condition(), "enc_job": None,
    "draw_handle": None, "read_handle": None, "read_pending": None, "fps_meas": 0.0, "fps_count": 0, "fps_t": 0.0,
    "usb_dev": None, "rendering": False, "render_kind": "", "render_saved": None,
    "render_done": None, "render_state": "", "render_t0": 0.0,
    "autofocus": False, "last_af": 0.0, "qr_key": "", "qr_icon": 0,
}


# ================================================================ утилиты
def local_ip():
    s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    try:
        s.connect(("10.255.255.255", 1))
        return s.getsockname()[0]
    except Exception:
        return "127.0.0.1"
    finally:
        s.close()


def _wrap(a):
    return (a + math.pi) % (2 * math.pi) - math.pi


def _heading(rot3):
    fwd = rot3 @ Vector((0.0, 0.0, -1.0))
    if Vector((fwd.x, fwd.y)).length < 0.2:
        fwd = rot3 @ Vector((0.0, 1.0, 0.0))
    return math.atan2(fwd.y, fwd.x)


def _props():
    return bpy.context.scene.phonecam


def _cam():
    p = _props()
    cam = p.camera or bpy.context.scene.camera
    if cam is not None and cam.type == 'CAMERA':
        return cam
    return None


def _set_world(cam, world):
    if cam.parent is not None:
        world = (cam.parent.matrix_world @ cam.matrix_parent_inverse).inverted() @ world
    ll, lr, _ = world.decompose()
    cam.location = ll
    if cam.rotation_mode == 'QUATERNION':
        cam.rotation_quaternion = lr
    else:
        if cam.rotation_mode == 'AXIS_ANGLE':
            cam.rotation_mode = 'XYZ'
        cam.rotation_euler = lr.to_euler(cam.rotation_mode, cam.rotation_euler)
    return ll, lr


def _level_camera(cam):
    yaw = _heading(cam.matrix_world.to_3x3().normalized())
    e = Euler((math.radians(90.0), 0.0, yaw - math.radians(90.0)), 'XYZ')
    _set_world(cam, Matrix.LocRotScale(cam.matrix_world.to_translation(), e.to_quaternion(), None))


def _view_areas():
    for win in bpy.context.window_manager.windows:
        for area in win.screen.areas:
            if area.type == 'VIEW_3D':
                yield win, area


def _is_playing():
    return any(w.screen and w.screen.is_animation_playing for w in bpy.context.window_manager.windows)


def _play(on):
    if on == _is_playing():
        return
    areas = list(_view_areas())
    if areas:
        kw = {"window": areas[0][0], "area": areas[0][1]}
    elif bpy.context.window_manager.windows:
        kw = {"window": bpy.context.window_manager.windows[0]}
    else:
        return
    with bpy.context.temp_override(**kw):
        bpy.ops.screen.animation_play()


# ================================================================ сеть (фоновые потоки)
def _out(data):
    """Отправка пакета: по кабелю, если он есть, иначе по Wi-Fi. Шифрует при PIN."""
    box = _st["box"]
    if box is not None:
        try:
            data = box.seal(data)
        except Exception:
            return
    tcp = _st["tcp"]
    if tcp is not None:
        try:
            with _st["tcp_lock"]:
                usbmux.send_framed(tcp, data)
            return
        except OSError:
            _st["tcp"] = None
    udp, addr = _st["udp"], _st["addr"]
    if udp is not None and addr is not None:
        try:
            udp.sendto(data, addr)
        except OSError:
            pass


def _out_json(obj):
    _out(json.dumps(obj, ensure_ascii=False).encode("utf-8"))


# ---- провалы связи: позы идут 60 раз/с; пауза >80 мс — Wi-Fi задержал/потерял пакеты (часто AirDrop на Mac).
# 3+ провала за 10 с — телефон показывает подсказку.
_net = {"last": 0.0, "gaps": []}


def _net_mark(route):
    now = time.time()
    lp, _net["last"] = _net["last"], now
    if route != "usb" and lp and 0.08 < now - lp < 3.0:
        _net["gaps"].append(now)


def _net_warn():
    now = time.time()
    _net["gaps"] = [x for x in _net["gaps"] if now - x < 10.0]
    return len(_net["gaps"]) >= 3 and _st["tcp"] is None


def _ingest(data, route, addr=None):
    box = _st["box"]
    if box is not None:
        plain = box.open(data)
        if plain is None:
            # без кода/неверный код: сообщаем, что нужен PIN (открытым текстом)
            now = time.time()
            if now - _st["last_need_pin"] > 0.5:
                _st["last_need_pin"] = now
                msg = json.dumps({"type": "status", "auth": False, "need_pin": True}).encode()
                try:
                    if route == "udp" and addr is not None:
                        _st["udp"].sendto(msg, addr)
                    elif route == "usb" and _st["tcp"] is not None:
                        with _st["tcp_lock"]:
                            usbmux.send_framed(_st["tcp"], msg)
                except OSError:
                    pass
            _st["authed"] = False
            return
        data = plain
    try:
        msg = json.loads(data.decode("utf-8"))
    except Exception:
        return
    if route == "udp":
        _st["addr"] = addr
    _st["route"] = "кабель" if _st["tcp"] is not None else "Wi-Fi"
    _st["authed"] = True
    _st["last_packet"] = time.time()
    _st["packets"] += 1
    t = msg.get("type")
    if t == "pose":
        _st["pose_q"].append(msg)
        _net_mark(route)
    elif t == "joy":
        _st["joy"] = msg
        _st["joy_t"] = time.time()
    elif t == "cmd":
        _st["cmd_q"].append(msg)


def _udp_loop(sock):
    while _st["running"] and _st["udp"] is sock:
        try:
            data, addr = sock.recvfrom(65535)
        except socket.timeout:
            continue
        except OSError:
            break
        _ingest(data, "udp", addr)


def _usb_loop():
    backoff = 0.0
    while _st["running"]:
        if not _st.get("usb_enabled", True):
            time.sleep(1.0)
            continue
        # кабель «дребезжит» (iPhone на лимите зарядки 80% то берёт, то бросает питание и рвёт USB):
        # не дёргаемся туда-сюда, а на время остаёмся на Wi-Fi
        if time.time() < _st.get("usb_retry_at", 0.0):
            time.sleep(1.0)
            continue
        try:
            devs = usbmux.list_usb_devices()
        except Exception:
            devs = []
        tcp = None
        d = None
        for d in devs:
            try:
                tcp = usbmux.connect(d, USB_PORT)
                break
            except Exception:
                tcp = None
        if tcp is None:
            time.sleep(1.5)
            continue
        _st["tcp"] = tcp
        _st["usb_dev"] = d
        t_conn = time.time()
        try:
            usbmux.send_framed(tcp, b'{"type":"hello_usb"}')
            tcp.settimeout(1.0)
            while _st["running"] and _st["tcp"] is tcp and _st.get("usb_enabled", True):
                try:
                    _ingest(usbmux.recv_framed(tcp), "usb")
                except socket.timeout:
                    continue
        except Exception:
            pass
        _st["tcp"] = None
        try:
            tcp.close()
        except Exception:
            pass
        if _st["running"] and time.time() - t_conn < 15.0:
            backoff = min(60.0, max(5.0, backoff * 2))
            _st["usb_retry_at"] = time.time() + backoff
            print("PhoneCam: USB unstable, staying on Wi-Fi for %ds" % backoff)
        else:
            backoff = 0.0
        time.sleep(0.5)


def _encoder_loop():
    cv = _st["enc_cv"]
    while _st["running"]:
        with cv:
            while _st["enc_job"] is None and _st["running"]:
                cv.wait(0.5)
            job = _st["enc_job"]
            _st["enc_job"] = None
        if job is None:
            continue
        raw, W, H = job
        try:
            img = PILImage.frombuffer("RGBA", (W, H), raw, "raw", "RGBA", 0, -1).convert("RGB")
            bio = _io.BytesIO()
            img.save(bio, "JPEG", quality=int(_st["jpeg_q"]), optimize=False)
            _send_image(bio.getvalue())
        except Exception as e:
            print("PhoneCam encode:", e)


def _send_image(jpeg):
    _st["frame_id"] = (_st["frame_id"] + 1) & 0xFFFFFFFF
    fid = _st["frame_id"]
    size = CHUNK_USB if _st["tcp"] is not None else CHUNK_UDP
    cnt = (len(jpeg) + size - 1) // size
    if cnt > 400:
        _st["jpeg_q"] = max(30, _st["jpeg_q"] - 10)
        return
    for i in range(cnt):
        _out(IMG_MAGIC + struct.pack(">IHH", fid, i, cnt) + jpeg[i * size:(i + 1) * size])
    _st["frames_sent"] += 1
    now = time.time()
    _st["fps_count"] += 1
    if now - _st["fps_t"] >= 1.0:
        _st["fps_meas"] = _st["fps_count"] / (now - _st["fps_t"])
        _st["fps_count"] = 0
        _st["fps_t"] = now


# ================================================================ поза
def _recenter_now(cam, ploc, prot):
    bl, br, _ = cam.matrix_world.decompose()
    _st["base_loc"] = bl
    yaw = _heading(br.to_matrix()) - _heading(prot.to_matrix())
    _st["yaw_fix"] = Matrix.Rotation(yaw, 3, 'Z')
    _st["origin_loc"] = ploc.copy()
    e = (_st["yaw_fix"] @ prot.to_matrix()).to_euler('XYZ')
    _st["yaw0"] = e.z
    _st["yaw_prev_raw"] = e.z
    _st["yaw_acc"] = e.z
    _st["joy_pos"] = Vector((0.0, 0.0, 0.0))
    _st["joy_yaw"] = 0.0
    if _st["home"] is None:
        _st["home"] = cam.matrix_world.copy()
    _st["recenter"] = False
    _st["smooth_loc"] = None
    _st["smooth_rot"] = None


def _apply_pose(msg):
    cam = _cam()
    if cam is None:
        return
    p = _props()
    vals = msg.get("m")
    if not vals or len(vals) != 16:
        return

    # --- удержание при потере трекинга: камера стоит, потом продолжаем без скачка
    ok = msg.get("ok", True)
    if not ok:
        if _st["track_ok"]:
            _st["holds"] += 1
        _st["track_ok"] = False
        return
    m = AR_TO_BL @ Matrix((vals[0:4], vals[4:8], vals[8:12], vals[12:16]))
    ploc, prot, _ = m.decompose()
    t = msg.get("t")
    if not _st["track_ok"]:
        _st["track_ok"] = True
        _st["recenter"] = True
    elif _st["prev_ploc"] is not None and t is not None and _st["prev_t"] is not None:
        dt_p = float(t) - _st["prev_t"]
        if 0 < dt_p < 0.2 and (ploc - _st["prev_ploc"]).length > 0.35:   # скачок трекинга
            _st["recenter"] = True
            _st["holds"] += 1
    _st["prev_ploc"] = ploc.copy()
    _st["prev_t"] = float(t) if t is not None else None

    if _st["recenter"] or _st["yaw_fix"] is None:
        _recenter_now(cam, ploc, prot)

    e = (_st["yaw_fix"] @ prot.to_matrix()).to_euler('XYZ')
    d = _wrap(e.z - _st["yaw_prev_raw"])
    _st["yaw_prev_raw"] = e.z
    _st["yaw_acc"] += d
    k = p.sensitivity
    tilt = math.radians(90.0) + (e.x - math.radians(90.0)) * k + _st["joy_tilt"]
    roll = 0.0 if p.lock_roll else e.y * k
    yaw = _st["yaw0"] + (_st["yaw_acc"] - _st["yaw0"]) * k + _st["joy_yaw"]
    tilt = min(max(tilt, 0.001), math.pi - 0.001)
    rot = Euler((tilt, roll, yaw), 'XYZ').to_quaternion()

    if p.lock_position:
        dpos = Vector((0.0, 0.0, 0.0))
    else:
        dpos = _st["yaw_fix"] @ (ploc - _st["origin_loc"]) * p.scale
        if p.lock_height:
            dpos.z = 0.0
    loc = _st["base_loc"] + dpos + _st["joy_pos"]

    lens = cam.data.lens
    f = msg.get("f")
    if f:
        lens = max(1.0, float(f))
    T = _orbit_point() if _st["orbit"] else None
    if T is not None:
        # орбита: камера на сфере вокруг объекта и всегда смотрит на него
        r = _st["orbit_r"]
        if _st["dolly"]:
            r = r * (lens / max(_st["dolly_f0"], 1.0))
        az, el = _st["orbit_az"], _st["orbit_el"]
        loc = T + Vector((r * math.cos(el) * math.cos(az), r * math.cos(el) * math.sin(az), r * math.sin(el))) + dpos
        look = T - loc
        if look.length > 1e-4:
            rot = look.normalized().to_track_quat('-Z', 'Y')
            if not p.lock_roll and abs(e.y) > 1e-4:   # лёгкий крен руки остаётся живым
                rot = rot @ Euler((0.0, 0.0, -e.y * k), 'XYZ').to_quaternion()
    elif _st["dolly"]:
        fwd = rot.to_matrix() @ Vector((0.0, 0.0, -1.0))
        want = _st["dolly_d0"] * (lens / max(_st["dolly_f0"], 1.0))
        tgt = p.dolly_target
        if tgt is not None:   # движущаяся цель: держим нужную дистанцию до неё
            have = (tgt.matrix_world.to_translation() - loc).dot(fwd)
            loc = loc + fwd * (have - want)
        else:
            loc = loc + fwd * (_st["dolly_d0"] - want)

    now = time.time()
    tt = float(t) if t is not None else now   # время кадра телефона — ровный шаг даже при пачках по Wi-Fi
    dt = min(0.1, max(0.001, tt - _st["last_apply"])) if _st["last_apply"] else 1 / 60
    _st["last_apply"] = tt
    if _st["smooth_rot"] is None:
        sr, sl = rot, loc
    else:
        ar = 1.0 - (min(0.95, p.smoothing) * 0.9) ** (dt * 60.0)
        al = 1.0 - (min(0.95, p.pos_smoothing) * 0.9) ** (dt * 60.0)
        sr = _st["smooth_rot"].slerp(rot, ar)
        sl = _st["smooth_loc"].lerp(loc, al)
    _st["smooth_rot"], _st["smooth_loc"] = sr, sl

    ll, lr = _set_world(cam, Matrix.LocRotScale(sl, sr, None))
    if f:
        cam.data.sensor_fit = 'AUTO'
        cam.data.sensor_width = 36.0
        cam.data.lens = lens

    if _st["recording"]:
        _st["samples"].append((float(t) if t is not None else now, ll.copy(), lr.copy(), cam.data.lens))


def _orbit_point():
    """Центр орбиты: выбранный объект (его центр по габаритам) или 3D-курсор."""
    sc = bpy.context.scene
    obj = sc.objects.get(_st["orbit_target"]) if _st["orbit_target"] else None
    if obj is None:
        return sc.cursor.location.copy() if _st["orbit_target"] == "" else None
    if obj.type == 'MESH' and obj.bound_box:
        c = sum((Vector(b) for b in obj.bound_box), Vector()) / 8.0
        return obj.matrix_world @ c
    return obj.matrix_world.to_translation()


def _orbit_start(name):
    cam = _cam()
    _st["orbit_target"] = name or ""
    T = _orbit_point()
    if cam is None or T is None:
        _st["orbit"] = False
        return
    d = cam.matrix_world.to_translation() - T
    r = max(0.3, d.length)
    _st["orbit_r"] = r
    _st["orbit_az"] = math.atan2(d.y, d.x)
    _st["orbit_el"] = math.asin(max(-1.0, min(1.0, d.z / r)))
    if _st["dolly"]:
        _st["dolly_f0"] = cam.data.lens
    _st["orbit"] = True
    _st["recenter"] = True


def _integrate_joy(dt):
    j = _st["joy"]
    if not j or time.time() - _st["joy_t"] > 0.3:
        return
    p = _props()
    rs = math.radians(_st["joy_rot_speed"])
    if _st["orbit"]:
        # левый стик: вбок — облёт, вперёд/назад — ближе/дальше; правый: вверх/вниз — высота, вбок — тоже облёт
        _st["orbit_az"] -= (float(j.get("truck", 0.0)) + float(j.get("pan", 0.0))) * rs * dt
        _st["orbit_el"] += (float(j.get("tilt", 0.0)) + float(j.get("boom", 0.0)) * 0.5) * rs * dt
        _st["orbit_el"] = max(math.radians(-85), min(math.radians(85), _st["orbit_el"]))
        _st["orbit_r"] = max(0.3, _st["orbit_r"] - float(j.get("dolly", 0.0)) * _st["joy_move_speed"] * dt)
        return
    _st["joy_yaw"] += -float(j.get("pan", 0.0)) * rs * dt
    _st["joy_tilt"] += float(j.get("tilt", 0.0)) * rs * dt
    cam = _cam()
    if cam is None:
        return
    h = _heading(cam.matrix_world.to_3x3().normalized())
    fwd = Vector((math.cos(h), math.sin(h), 0.0))
    right = Vector((math.sin(h), -math.cos(h), 0.0))
    up = Vector((0.0, 0.0, 1.0))
    v = right * float(j.get("truck", 0.0)) + fwd * float(j.get("dolly", 0.0))
    _st["joy_pos"] += v * _st["joy_move_speed"] * dt   # не зависит от «ход ×»
    _st["joy_pos"] += up * (float(j.get("boom", 0.0)) * _st["joy_height_speed"] * dt)


# ================================================================ запись и дубли
def _take_actions():
    return sorted([a for a in bpy.data.actions if a.name.startswith("PhoneCam_Take_")
                   and not a.name.endswith("_lens")], key=lambda a: a.name)


def _assign_action(idb, act):
    ad = idb.animation_data_create()
    ad.action = act
    if act is not None and hasattr(ad, "action_slot") and ad.action_slot is None:
        want = 'OBJECT' if isinstance(idb, bpy.types.Object) else 'CAMERA'
        for slot in getattr(act, "slots", []):
            if getattr(slot, "target_id_type", None) == want:
                ad.action_slot = slot
                break


def _start_rec(from_current=False, loop=False):
    cam = _cam()
    if cam is None:
        return
    sc = bpy.context.scene
    for idb in (cam, cam.data):
        ad = idb.animation_data
        if ad and ad.action:
            ad.action.use_fake_user = True
            ad.action = None
    nums = [int(a.name[14:16]) for a in bpy.data.actions
            if a.name.startswith("PhoneCam_Take_") and a.name[14:16].isdigit()]
    _st["take"] = max([0] + nums) + 1
    _st["rec_from"] = sc.frame_current if from_current else sc.frame_start
    _st["rec_loop"] = loop
    sc.frame_set(_st["rec_from"])
    _st["samples"] = []
    if _st["sync_prev"] is None:
        _st["sync_prev"] = sc.sync_mode
    sc.sync_mode = 'FRAME_DROP'
    _st["recording"] = True
    _st["rec_prev_frame"] = None
    _play(True)


def _bake_take(cam, sc):
    smp = _st.get("samples") or []
    if len(smp) < 2:
        return
    t0 = smp[0][0]
    fps = sc.render.fps / sc.render.fps_base
    start = _st["rec_from"]
    last_f = min(sc.frame_end, start + int((smp[-1][0] - t0) * fps))
    rot_q = cam.rotation_mode == 'QUATERNION'
    prev_e = cam.rotation_euler.copy()
    j = 0
    for fr in range(start, last_f + 1):
        t = t0 + (fr - start) / fps
        while j < len(smp) - 2 and smp[j + 1][0] < t:
            j += 1
        a, b = smp[j], smp[j + 1]
        span = b[0] - a[0]
        k = 0.0 if span <= 0 else min(1.0, max(0.0, (t - a[0]) / span))
        cam.location = a[1].lerp(b[1], k)
        q = a[2].slerp(b[2], k)
        if rot_q:
            cam.rotation_quaternion = q
            cam.keyframe_insert("rotation_quaternion", frame=fr)
        else:
            e = q.to_euler(cam.rotation_mode, prev_e)
            prev_e = e
            cam.rotation_euler = e
            cam.keyframe_insert("rotation_euler", frame=fr)
        cam.keyframe_insert("location", frame=fr)
        cam.data.lens = a[3] + (b[3] - a[3]) * k
        cam.data.keyframe_insert("lens", frame=fr)


def _stop_rec(auto=False):
    if not _st["recording"]:
        return
    _st["recording"] = False
    sc = bpy.context.scene
    cam = _cam()
    if cam is not None:
        _bake_take(cam, sc)
        _st["samples"] = []
        name = "PhoneCam_Take_%02d" % _st["take"]
        seen = []
        for idb, suffix in ((cam, ""), (cam.data, "_lens")):
            ad = idb.animation_data
            if ad and ad.action and ad.action not in seen:
                ad.action.name = name if not seen else name + suffix
                ad.action.use_fake_user = True
                seen.append(ad.action)
        if _st["ghost_on"]:
            try:
                _ghost_build(name)
            except Exception as e:
                print("PhoneCam ghost:", e)
    if auto and _st["rec_loop"]:
        _st["restart_rec"] = True
    else:
        if _st.get("sync_prev"):
            sc.sync_mode = _st["sync_prev"]
            _st["sync_prev"] = None
        _st["stop_playback"] = True


@bpy.app.handlers.persistent
def _on_frame(scene, depsgraph=None):
    if not _st["recording"]:
        return
    fr = scene.frame_current
    prev = _st["rec_prev_frame"]
    if prev is not None and fr < prev:
        _stop_rec(auto=True)
        return
    _st["rec_prev_frame"] = fr
    if fr >= scene.frame_end:
        _stop_rec(auto=True)



# ================================================================ инструменты дублей: сглаживание, призрак, промпт
def _fcurves(act):
    """Все F-кривые экшена (и старый, и слоёный API Blender 4.4+/5.x)."""
    out = []
    for layer in getattr(act, "layers", []):
        for strip in layer.strips:
            for cb in getattr(strip, "channelbags", []):
                out.extend(cb.fcurves)
    if not out:
        try:
            out = list(act.fcurves)
        except Exception:
            pass
    return out


def _fc_map(act):
    return {(f.data_path, f.array_index): f for f in _fcurves(act)} if act else {}


def _gauss(vals, sigma):
    n = len(vals)
    if sigma < 0.3 or n < 3:
        return list(vals)
    r = int(math.ceil(sigma * 3))
    w = [math.exp(-0.5 * (k / sigma) ** 2) for k in range(-r, r + 1)]
    sw = sum(w)
    a = np.asarray(vals, dtype=np.float64)
    # нечётное отражение на краях: сохраняет направление движения в начале и в конце
    left = 2 * a[0] - a[1:r + 1][::-1] if n > r else np.full(r, a[0])
    right = 2 * a[-1] - a[-r - 1:-1][::-1] if n > r else np.full(r, a[-1])
    pad = np.concatenate([left, a, right])
    k = np.asarray(w) / sw
    return list(np.convolve(pad, k, mode="valid")[:n])


def _take_smooth(name, amount, what):
    act = bpy.data.actions.get(name or "")
    if act is None:
        return
    fcs = [f for f in _fcurves(act) if f.data_path in ("location", "rotation_euler", "rotation_quaternion")]
    if "pc_orig" not in act:
        act["pc_orig"] = json.dumps({"%s|%d" % (f.data_path, f.array_index): [kp.co[1] for kp in f.keyframe_points]
                                     for f in fcs})
    orig = json.loads(act["pc_orig"])
    amount = max(0.0, min(1.0, float(amount)))
    fps = bpy.context.scene.render.fps / bpy.context.scene.render.fps_base
    sigma = amount * 0.5 * fps            # до ~0,5 с
    for f in fcs:
        vals = orig.get("%s|%d" % (f.data_path, f.array_index))
        if not vals or len(vals) != len(f.keyframe_points):
            continue
        is_pos = f.data_path == "location"
        use = what == "all" or (what == "pos" and is_pos) or (what == "rot" and not is_pos)
        new = _gauss(vals, sigma) if use else vals
        for kp, v in zip(f.keyframe_points, new):
            kp.co[1] = v
            kp.handle_left[1] = v
            kp.handle_right[1] = v
        f.update()
    act["pc_smooth"] = amount
    act["pc_smooth_what"] = what
    if _st["ghost_on"] and _st["ghost_name"] == act.name:
        _ghost_build(act.name)


def _take_path(name, step=1):
    """Список (кадр, позиция, кватернион) по экшену дубля."""
    act = bpy.data.actions.get(name or "")
    if act is None:
        return []
    m = _fc_map(act)
    locs = [m.get(("location", i)) for i in range(3)]
    if not all(locs):
        return []
    frames = [kp.co[0] for kp in locs[0].keyframe_points]
    if not frames:
        return []
    f0, f1 = int(min(frames)), int(max(frames))
    qf = [m.get(("rotation_quaternion", i)) for i in range(4)]
    ef = [m.get(("rotation_euler", i)) for i in range(3)]
    cam = _cam()
    mode = cam.rotation_mode if cam else 'XYZ'
    out = []
    for fr in range(f0, f1 + 1, step):
        loc = Vector([c.evaluate(fr) for c in locs])
        if all(qf):
            q = Matrix.Identity(3).to_quaternion()
            q.w, q.x, q.y, q.z = [c.evaluate(fr) for c in qf]
            q.normalize()
        elif all(ef):
            q = Euler([c.evaluate(fr) for c in ef], mode if mode not in ('QUATERNION', 'AXIS_ANGLE') else 'XYZ').to_quaternion()
        else:
            q = cam.matrix_world.to_quaternion() if cam else Matrix.Identity(3).to_quaternion()
        out.append((fr, loc, q))
    return out


GHOST = "PhoneCam_Ghost"


def _ghost_clear():
    ob = bpy.data.objects.get(GHOST)
    if ob is not None:
        data = ob.data
        bpy.data.objects.remove(ob)
        if data is not None and data.users == 0:
            bpy.data.curves.remove(data)


def _ghost_build(name):
    _ghost_clear()
    path = _take_path(name)
    if len(path) < 2:
        return
    cu = bpy.data.curves.new(GHOST, 'CURVE')
    cu.dimensions = '3D'
    length = sum((path[i + 1][1] - path[i][1]).length for i in range(len(path) - 1))
    cu.bevel_depth = max(0.004, min(0.04, length * 0.004))
    cu.bevel_resolution = 1
    sp = cu.splines.new('POLY')
    sp.points.add(len(path) - 1)
    for pt, (_, loc, _) in zip(sp.points, path):
        pt.co = (loc.x, loc.y, loc.z, 1.0)
    mat = bpy.data.materials.get(GHOST) or bpy.data.materials.new(GHOST)
    mat.diffuse_color = (0.8, 1.0, 0.2, 1.0)
    try:
        mat.use_nodes = True
        nt = mat.node_tree
        nt.nodes.clear()
        em = nt.nodes.new("ShaderNodeEmission")
        em.inputs["Color"].default_value = (0.8, 1.0, 0.2, 1.0)
        em.inputs["Strength"].default_value = 3.0
        outn = nt.nodes.new("ShaderNodeOutputMaterial")
        nt.links.new(em.outputs[0], outn.inputs[0])
    except Exception:
        pass
    cu.materials.append(mat)
    ob = bpy.data.objects.new(GHOST, cu)
    ob.hide_render = True
    ob.hide_select = True
    ob.color = (0.8, 1.0, 0.2, 1.0)
    bpy.context.scene.collection.objects.link(ob)
    _st["ghost_name"] = name


def _ghost_set(on, name=None):
    _st["ghost_on"] = bool(on)
    if not on:
        _ghost_clear()
        return
    takes = _take_actions()
    if not name:
        cam = _cam()
        ad = cam.animation_data if cam else None
        name = ad.action.name if ad and ad.action and ad.action.name.startswith("PhoneCam_Take_") else \
            (takes[-1].name if takes else "")
    if name:
        _ghost_build(name)


def _describe_take(name):
    """Разбирает движение камеры в дубле и пишет промпт для ИИ-видео (EN) и описание (RU)."""
    path = _take_path(name)
    if len(path) < 3:
        return None
    sc = bpy.context.scene
    fps = sc.render.fps / sc.render.fps_base
    dur = (path[-1][0] - path[0][0]) / fps
    lens_act = bpy.data.actions.get(name + "_lens")
    lf = _fc_map(lens_act).get(("lens", 0)) if lens_act else None
    if lf is None:
        lf = _fc_map(bpy.data.actions.get(name)).get(("lens", 0))
    cam = _cam()
    lens0 = lf.evaluate(path[0][0]) if lf else (cam.data.lens if cam else 35)
    lens1 = lf.evaluate(path[-1][0]) if lf else lens0

    def fwd(q):
        return q @ Vector((0, 0, -1))

    def heading(q):
        v = fwd(q)
        return math.atan2(v.y, v.x)

    def pitch(q):
        v = fwd(q)
        return math.degrees(math.asin(max(-1, min(1, v.z))))

    # базис стартового кадра (по горизонту)
    h0 = heading(path[0][2])
    F = Vector((math.cos(h0), math.sin(h0), 0))
    R = Vector((math.sin(h0), -math.cos(h0), 0))
    total = sum((path[i + 1][1] - path[i][1]).length for i in range(len(path) - 1))
    scale = max(total, 1e-6)

    def seg_info(a, b):
        p0, p1 = path[a], path[b]
        d = p1[1] - p0[1]
        hh = 0.0
        for i in range(a, b):
            dh = heading(path[i + 1][2]) - heading(path[i][2])
            hh += (dh + math.pi) % (2 * math.pi) - math.pi
        return {"fwd": d.dot(F), "right": d.dot(R), "up": d.z, "yaw": math.degrees(hh),
                "pitch": pitch(p1[2]) - pitch(p0[2]),
                "len": sum((path[i + 1][1] - path[i][1]).length for i in range(a, b))}

    def classify(si):
        acts = []
        L = max(si["len"], 1e-6)
        thr = max(0.08 * scale, 0.02)
        yaw = si["yaw"]
        orbit = abs(yaw) > 25 and abs(si["right"]) > 0.35 * L and si["right"] * yaw > 0
        if orbit:
            acts.append(("orbit_r" if si["right"] > 0 else "orbit_l", abs(yaw)))
        else:
            if abs(yaw) > 12:
                acts.append(("pan_l" if yaw > 0 else "pan_r", abs(yaw)))
            if abs(si["right"]) > thr:
                acts.append(("truck_r" if si["right"] > 0 else "truck_l", abs(si["right"])))
        if abs(si["fwd"]) > thr:
            acts.append(("push" if si["fwd"] > 0 else "pull", abs(si["fwd"])))
        if abs(si["up"]) > thr * 0.8:
            acts.append(("rise" if si["up"] > 0 else "fall", abs(si["up"])))
        if abs(si["pitch"]) > 10:
            acts.append(("tilt_u" if si["pitch"] > 0 else "tilt_d", abs(si["pitch"])))
        return acts

    EN = {"orbit_r": "arc/orbit right around the subject (%d°)", "orbit_l": "arc/orbit left around the subject (%d°)",
          "pan_l": "pan left %d°", "pan_r": "pan right %d°", "truck_r": "truck right", "truck_l": "truck left",
          "push": "push in toward the subject", "pull": "pull back", "rise": "crane up", "fall": "crane down",
          "tilt_u": "tilt up %d°", "tilt_d": "tilt down %d°"}
    RU = {"orbit_r": "облёт объекта вправо (%d°)", "orbit_l": "облёт объекта влево (%d°)",
          "pan_l": "панорама влево %d°", "pan_r": "панорама вправо %d°", "truck_r": "сдвиг вправо",
          "truck_l": "сдвиг влево", "push": "наезд на объект", "pull": "отъезд назад", "rise": "подъём камеры",
          "fall": "опускание камеры", "tilt_u": "наклон вверх %d°", "tilt_d": "наклон вниз %d°"}

    def words(acts, tbl):
        out = []
        for k, v in acts:
            t = tbl[k]
            out.append(t % int(round(v)) if "%d" in t else t)
        return out

    n = len(path) - 1
    thirds = [(0, n // 3), (n // 3, 2 * n // 3), (2 * n // 3, n)]
    phases = []
    for a, b in thirds:
        acts = classify(seg_info(a, b)) if b > a else []
        keys = tuple(k for k, _ in acts[:2])
        if phases and phases[-1][0] == keys:
            # объединяем одинаковые фазы
            prev = dict(phases[-1][1]); [prev.__setitem__(k, prev.get(k, 0) + v) for k, v in acts[:2]]
            phases[-1] = (keys, list(prev.items()))
        else:
            phases.append((keys, acts[:2]))
    phases = [ph for ph in phases if ph[0]]

    # скорость: разгон/торможение
    sp = [(path[i + 1][1] - path[i][1]).length for i in range(n)]
    q = max(1, n // 5)
    mid = sum(sp[q:-q]) / max(1, len(sp[q:-q])) if n > 2 * q else sum(sp) / max(1, n)
    s_in, s_out = sum(sp[:q]) / q, sum(sp[-q:]) / q
    ease_in = mid > 0 and s_in < 0.6 * mid
    ease_out = mid > 0 and s_out < 0.6 * mid
    avg = total / max(dur, 1e-3)
    # тряска: отклонение направления от сглаженного
    fw = [fwd(p[2]) for p in path]
    sm = [Vector(v) for v in zip(*[_gauss([f[i] for f in fw], max(2.0, fps * 0.15)) for i in range(3)])]
    jitter = sum(math.degrees(fw[i].angle(sm[i].normalized(), 0)) for i in range(len(fw))) / len(fw)
    p_avg = sum(pitch(p[2]) for p in path) / len(path)

    def speed_en():
        if avg < 0.15 * max(1.0, total / 3): return "slow"
        return "smooth" if avg < 1.2 else "fast"
    spd_en = "very slow" if avg < 0.2 else ("slow" if avg < 0.6 else ("steady" if avg < 1.5 else "fast"))
    spd_ru = {"very slow": "очень медленный", "slow": "медленный", "steady": "ровный", "fast": "быстрый"}[spd_en]

    en_parts, ru_parts = [], []
    if not phases:
        en_parts.append("static locked-off shot")
        ru_parts.append("статичный кадр")
    else:
        for i, (_, acts) in enumerate(phases):
            e = " combined with a ".join(words(acts, EN)) if len(acts) > 1 else words(acts, EN)[0]
            r = ", одновременно ".join(words(acts, RU)) if len(acts) > 1 else words(acts, RU)[0]
            if len(phases) > 1:
                e = ("starts with a " if i == 0 else ("then a " if i < len(phases) - 1 else "ends with a ")) + e
                r = ("сначала " if i == 0 else ("затем " if i < len(phases) - 1 else "в конце ")) + r
            en_parts.append(e)
            ru_parts.append(r)
    if not phases:
        en = "Camera: static locked-off shot. "
        ru = "Камера: статичный кадр. "
    else:
        en = "Camera: %s move — %s. " % (spd_en, ", ".join(en_parts) if len(phases) > 1 else "a " + en_parts[0])
        ru = "Камера: %s темп — %s. " % (spd_ru, ", ".join(ru_parts))
    if ease_in and ease_out:
        en += "Gentle ease-in and ease-out. "
        ru += "Плавный разгон и плавная остановка. "
    elif ease_in:
        en += "Gentle ease-in start. "
        ru += "Плавный разгон в начале. "
    elif ease_out:
        en += "Slows down to a soft stop at the end. "
        ru += "Мягко тормозит в конце. "
    if p_avg < -20:
        en += "High angle looking down. "
        ru += "Верхний ракурс, взгляд сверху вниз. "
    elif p_avg > 12:
        en += "Low angle looking up. "
        ru += "Нижний ракурс, взгляд снизу вверх. "
    if jitter > 0.6:
        en += "Natural handheld shake. "
        ru += "Живая тряска, как с рук. "
    else:
        en += "Stabilized, gimbal-smooth motion. "
        ru += "Стабилизированное движение, как на стабилизаторе. "
    if abs(lens1 - lens0) > 4:
        en += "Lens zooms from %dmm to %dmm. " % (round(lens0), round(lens1))
        ru += "Зум объектива с %d мм до %d мм. " % (round(lens0), round(lens1))
    else:
        en += "%dmm lens. " % round(lens0)
        ru += "Объектив %d мм. " % round(lens0)
    secs = max(1, round(dur))
    en += "Single continuous shot, %d second%s, no cuts." % (secs, "" if secs == 1 else "s")
    ru += "Один непрерывный дубль, %d с, без склеек." % secs
    return {"type": "prompt", "take": name, "en": en, "ru": ru, "seconds": round(dur, 1),
            "path_m": round(total, 2)}


def _take_pose(name, fr):
    """Поза камеры в дубле на кадре fr (можно дробный): (позиция, кватернион, фокусное)."""
    act = bpy.data.actions.get(name or "")
    m = _fc_map(act)
    locs = [m.get(("location", i)) for i in range(3)]
    if not all(locs):
        return None
    loc = Vector([c.evaluate(fr) for c in locs])
    qf = [m.get(("rotation_quaternion", i)) for i in range(4)]
    ef = [m.get(("rotation_euler", i)) for i in range(3)]
    cam = _cam()
    if all(qf):
        q = Matrix.Identity(3).to_quaternion()
        q.w, q.x, q.y, q.z = [c.evaluate(fr) for c in qf]
        q.normalize()
    elif all(ef):
        mode = cam.rotation_mode if cam and cam.rotation_mode not in ('QUATERNION', 'AXIS_ANGLE') else 'XYZ'
        q = Euler([c.evaluate(fr) for c in ef], mode).to_quaternion()
    else:
        q = cam.matrix_world.to_quaternion() if cam else Matrix.Identity(3).to_quaternion()
    lf = _fc_map(bpy.data.actions.get(name + "_lens")).get(("lens", 0)) or m.get(("lens", 0))
    lens = lf.evaluate(fr) if lf else (cam.data.lens if cam else 35.0)
    return loc, q, lens


def _take_range(name):
    act = bpy.data.actions.get(name or "")
    loc = _fc_map(act).get(("location", 0))
    if loc is None or not len(loc.keyframe_points):
        return None
    fr = [kp.co[0] for kp in loc.keyframe_points]
    return int(min(fr)), int(max(fr))


def _make_take(poses, fr0):
    """Новый дубль из списка поз (позиция, кватернион, фокусное) начиная с кадра fr0."""
    cam = _cam()
    if cam is None or not poses:
        return ""
    for idb in (cam, cam.data):
        ad = idb.animation_data
        if ad and ad.action:
            ad.action.use_fake_user = True
            ad.action = None
    nums = [int(a.name[14:16]) for a in bpy.data.actions
            if a.name.startswith("PhoneCam_Take_") and a.name[14:16].isdigit()]
    num = max([0] + nums) + 1
    rot_q = cam.rotation_mode == 'QUATERNION'
    prev_e = cam.rotation_euler.copy()
    for i, (loc, q, lens) in enumerate(poses):
        fr = fr0 + i
        cam.location = loc
        if rot_q:
            cam.rotation_quaternion = q
            cam.keyframe_insert("rotation_quaternion", frame=fr)
        else:
            e = q.to_euler(cam.rotation_mode, prev_e)
            prev_e = e
            cam.rotation_euler = e
            cam.keyframe_insert("rotation_euler", frame=fr)
        cam.keyframe_insert("location", frame=fr)
        cam.data.lens = lens
        cam.data.keyframe_insert("lens", frame=fr)
    name = "PhoneCam_Take_%02d" % num
    seen = []
    for idb in (cam, cam.data):
        ad = idb.animation_data
        if ad and ad.action and ad.action not in seen:
            ad.action.name = name if not seen else name + "_lens"
            ad.action.use_fake_user = True
            seen.append(ad.action)
    _st["take"] = num
    return name


def _blend_pose(a, b, w):
    return a[0].lerp(b[0], w), a[1].slerp(b[1], w), a[2] + (b[2] - a[2]) * w


def _take_comp(parts, blend):
    """Склейка дубля из участков разных дублей с плавными переходами."""
    sc = bpy.context.scene
    parts = sorted([(str(p_.get("name", "")), int(p_.get("from", sc.frame_start))) for p_ in parts
                    if bpy.data.actions.get(str(p_.get("name", "")))], key=lambda x: x[1])
    if not parts:
        return ""
    parts[0] = (parts[0][0], sc.frame_start)
    rng = _take_range(parts[-1][0])
    end = max(sc.frame_end if rng is None else rng[1], parts[-1][1] + 1)
    end = min(end, sc.frame_end)
    half = max(1, int(blend)) / 2.0
    poses = []
    for fr in range(sc.frame_start, end + 1):
        k = max(i for i, (_, f0) in enumerate(parts) if f0 <= fr) if any(f0 <= fr for _, f0 in parts) else 0
        pose = _take_pose(parts[k][0], fr)
        # переход к следующему участку
        if k + 1 < len(parts) and fr > parts[k + 1][1] - half:
            b = parts[k + 1][1]
            w = (fr - (b - half)) / (2 * half)
            w = w * w * (3 - 2 * w)
            pose = _blend_pose(pose, _take_pose(parts[k + 1][0], fr), w)
        # окончание перехода от предыдущего участка
        if k > 0 and fr < parts[k][1] + half:
            b = parts[k][1]
            w = (fr - (b - half)) / (2 * half)
            w = w * w * (3 - 2 * w)
            pose = _blend_pose(_take_pose(parts[k - 1][0], fr), pose, w)
        poses.append(pose)
    return _make_take(poses, sc.frame_start)


SPEED_SHAPES = {
    "even": lambda u: 1.0,
    "slow_mid": lambda u: 1.0 - 0.7 * math.sin(math.pi * u),
    "fast_mid": lambda u: 0.3 + 0.7 * math.sin(math.pi * u),
    "ease_in": lambda u: 0.2 + 0.8 * u,
    "ease_out": lambda u: 1.0 - 0.8 * u,
}


def _take_speed(name, factor, shape):
    """Новый дубль с изменённой скоростью: общий множитель + профиль (медленнее в середине и т.п.)."""
    rng = _take_range(name)
    if rng is None:
        return ""
    f0, f1 = rng
    n_src = f1 - f0
    factor = max(0.25, min(4.0, float(factor)))
    n_out = max(2, int(round(n_src / factor)))
    fn = SPEED_SHAPES.get(shape, SPEED_SHAPES["even"])
    steps = 400
    cum = [0.0]
    for i in range(steps):
        cum.append(cum[-1] + max(0.02, fn((i + 0.5) / steps)))
    tot = cum[-1]
    poses = []
    for i in range(n_out + 1):
        u = i / n_out
        x = u * steps
        j = min(steps - 1, int(x))
        c = (cum[j] + (cum[j + 1] - cum[j]) * (x - j)) / tot
        poses.append(_take_pose(name, f0 + c * n_src))
    return _make_take(poses, f0)


CMP = "PhoneCam_Compare"


def _compare_set(on, a="", b=""):
    ob = bpy.data.objects.get(CMP)
    if ob is not None:
        data = ob.data
        bpy.data.objects.remove(ob)
        if data is not None and data.users == 0:
            bpy.data.cameras.remove(data)
    _st["compare"] = False
    _st["compare_a"], _st["compare_b"] = "", ""
    if not on or not bpy.data.actions.get(b):
        return
    cam = _cam()
    if cam is None:
        return
    if a and bpy.data.actions.get(a):
        _assign_action(cam, bpy.data.actions[a])
        _assign_action(cam.data, bpy.data.actions.get(a + "_lens") or bpy.data.actions[a])
    ob = bpy.data.objects.new(CMP, cam.data.copy())   # в сцену не добавляем — только для картинки
    ob.data.animation_data_clear()
    _st["compare"] = True
    _st["compare_a"], _st["compare_b"] = a, b
    bpy.context.scene.frame_set(bpy.context.scene.frame_start)


def _beat_markers(frames):
    sc = bpy.context.scene
    for m in list(sc.timeline_markers):
        if m.name.startswith("♪"):
            sc.timeline_markers.remove(m)
    for i, fr in enumerate(frames[:400]):
        sc.timeline_markers.new("♪" if i % 4 else "♪1", frame=int(fr))


def _add_note(text, frame):
    text = str(text).strip()[:60]
    if text:
        bpy.context.scene.timeline_markers.new("🎙 " + text, frame=int(frame))


# ================================================================ файлы на телефон (рендеры)
def _offer_file(hdr, data):
    """Если компьютер сам не может открыть соединение с телефоном (macOS запретил локальную сеть),
    открываем порт у себя и зовём телефон: он заберёт файл сам. Ждём до 25 с."""
    srv = None
    try:
        srv = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
        srv.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        srv.bind(("0.0.0.0", FILE_PORT + 1))
        srv.listen(1)
        srv.settimeout(2.0)
        t_end = time.time() + 25.0
        while time.time() < t_end and _st["running"]:
            _out_json({"type": "file_ready", "port": FILE_PORT + 1})
            try:
                c, _ = srv.accept()
            except socket.timeout:
                continue
            c.settimeout(60)
            usbmux.send_framed(c, hdr)
            usbmux.send_framed(c, data)
            c.close()
            return True
    except Exception as e:
        print("PhoneCam file pull:", e)
    finally:
        if srv is not None:
            try:
                srv.close()
            except Exception:
                pass
    return False


def _send_file(data, meta):
    """Рендер → телефон. Маршруты по порядку: кабель, любой телефон по USB, Wi-Fi по адресу пакетов,
    запасной: телефон сам забирает файл. Повторяем до 2 минут, рендер не теряется."""
    import errno
    _st["render_state"] = "sending"
    hdr = json.dumps(meta, ensure_ascii=False).encode("utf-8")
    box = _st["box"]
    if box is not None:
        hdr, data = box.seal(hdr), box.seal(data)
    t_end = time.time() + 120.0
    while True:
        try:
            s = None
            errs = []
            if _st["tcp"] is not None and _st.get("usb_dev") is not None:
                try:
                    s = usbmux.connect(_st["usb_dev"], FILE_PORT)
                except Exception as e2:
                    errs.append(e2)
            if s is None:
                try:
                    for d in usbmux.list_usb_devices():
                        try:
                            s = usbmux.connect(d, FILE_PORT)
                            break
                        except Exception as e3:
                            errs.append(e3)
                except Exception:
                    pass
            if s is None and _st["addr"]:
                try:
                    s = socket.create_connection((_st["addr"][0], FILE_PORT), timeout=5)
                except Exception as e4:
                    errs.append(e4)
            if s is None and _offer_file(hdr, data):
                _st["render_state"] = "done"
                return
            if s is None:
                raise (errs[-1] if errs else ConnectionError("no phone address"))
            s.settimeout(60)
            usbmux.send_framed(s, hdr)
            usbmux.send_framed(s, data)
            s.close()
            _st["render_state"] = "done"
            return
        except Exception as e:
            print("PhoneCam file:", e)
            blocked = isinstance(e, OSError) and e.errno in (errno.EHOSTUNREACH, errno.EPERM, errno.EACCES) \
                and sys.platform == "darwin"
            _st["render_state"] = ("error: Mac blocks this app from the local network. Open System Settings > "
                                   "Privacy & Security > Local Network and turn it on, the video will arrive by itself."
                                   if blocked else "error: %s" % e)
            if time.time() > t_end or not _st["running"]:
                return
            time.sleep(3.0)


def _send_file_async(data, meta):
    threading.Thread(target=_send_file, args=(data, meta), daemon=True).start()


# ================================================================ рендер на телефон
@bpy.app.handlers.persistent
def _on_render_complete(scene, *_):
    if _st["rendering"]:
        _st["render_done"] = "ok"


@bpy.app.handlers.persistent
def _on_render_cancel(scene, *_):
    if _st["rendering"]:
        _st["render_done"] = "cancel"


def _render_start(kind, scale):
    if _st["rendering"]:
        return
    sc = bpy.context.scene
    r = sc.render
    ims = r.image_settings
    saved = {"filepath": r.filepath, "pct": r.resolution_percentage, "fmt": ims.file_format,
             "media": getattr(ims, "media_type", None), "cam": sc.camera,
             "disp": bpy.context.preferences.view.render_display_type,
             "use_ext": r.use_file_extension}
    if kind == "anim":
        saved.update(ff_format=r.ffmpeg.format, ff_codec=r.ffmpeg.codec,
                     ff_crf=r.ffmpeg.constant_rate_factor, ff_audio=r.ffmpeg.audio_codec,
                     fs=sc.frame_start, fe=sc.frame_end)
    _st["render_saved"] = saved
    cam = _cam()
    if cam is not None:
        sc.camera = cam
    if kind == "anim" and cam is not None:
        # рендерим именно выбранный дубль: его диапазон кадров, а не всю сцену
        try:
            act = cam.animation_data.action if cam.animation_data else None
            if act is not None and act.name.startswith("PhoneCam_Take_"):
                fr = act.frame_range
                sc.frame_start, sc.frame_end = int(fr[0]), max(int(fr[0]) + 1, int(round(fr[1])))
        except Exception as e:
            print("PhoneCam take range:", e)
    r.resolution_percentage = max(10, min(100, int(scale)))
    r.use_file_extension = True
    if kind == "anim":
        if hasattr(ims, "media_type"):
            ims.media_type = 'VIDEO'
        ims.file_format = 'FFMPEG'
        r.ffmpeg.format = 'MPEG4'
        r.ffmpeg.codec = 'H264'
        r.ffmpeg.constant_rate_factor = 'HIGH'
        r.ffmpeg.audio_codec = 'NONE'
        for f in os.listdir(TMP):
            if f.startswith("phonecam_anim"):
                try:
                    os.remove(os.path.join(TMP, f))
                except OSError:
                    pass
        r.filepath = os.path.join(TMP, "phonecam_anim_")
    else:
        if hasattr(ims, "media_type"):
            ims.media_type = 'IMAGE'
        ims.file_format = 'JPEG'
        ims.quality = 92
        r.filepath = os.path.join(TMP, "phonecam_still")
    bpy.context.preferences.view.render_display_type = 'NONE'   # без всплывающего окна
    _st.update(rendering=True, render_kind=kind, render_done=None, render_state="rendering",
               render_t0=time.time())
    areas = list(_view_areas())
    kw = {"window": areas[0][0]} if areas else {}
    with bpy.context.temp_override(**kw):
        bpy.ops.render.render('INVOKE_DEFAULT', animation=(kind == "anim"), write_still=(kind != "anim"))


def _render_finish():
    """Вызывается в главном потоке после окончания рендера."""
    status = _st["render_done"]
    kind = _st["render_kind"]
    sc = bpy.context.scene
    r = sc.render
    sv = _st["render_saved"] or {}
    data, name = None, ""
    if status == "ok":
        if kind == "anim":
            files = sorted((f for f in os.listdir(TMP) if f.startswith("phonecam_anim") and f.endswith(".mp4")),
                           key=lambda f: os.path.getmtime(os.path.join(TMP, f)))
            if files:
                path = os.path.join(TMP, files[-1])
                name = "CamMoves3D_%s.mp4" % time.strftime("%Y%m%d_%H%M%S")
        else:
            path = os.path.join(TMP, "phonecam_still.jpg")
            if not os.path.exists(path):   # write_still не сработал — сохраняем Render Result сами
                img = bpy.data.images.get("Render Result")
                if img is not None:
                    img.save_render(path, scene=sc)
            name = "CamMoves3D_%s.jpg" % time.strftime("%Y%m%d_%H%M%S")
        try:
            with open(path, "rb") as fh:
                data = fh.read()
        except Exception as e:
            print("PhoneCam render read:", e)
    # вернуть настройки сцены как были
    ims = r.image_settings
    try:
        if sv.get("media") is not None:
            ims.media_type = sv["media"]
        ims.file_format = sv.get("fmt", ims.file_format)
        if kind == "anim":
            r.ffmpeg.format = sv["ff_format"]
            r.ffmpeg.codec = sv["ff_codec"]
            r.ffmpeg.constant_rate_factor = sv["ff_crf"]
            r.ffmpeg.audio_codec = sv["ff_audio"]
        r.filepath = sv.get("filepath", r.filepath)
        r.resolution_percentage = sv.get("pct", r.resolution_percentage)
        r.use_file_extension = sv.get("use_ext", True)
        if sv.get("cam") is not None:
            sc.camera = sv["cam"]
        bpy.context.preferences.view.render_display_type = sv.get("disp", 'WINDOW')
        if "fs" in sv:
            sc.frame_start, sc.frame_end = sv["fs"], sv["fe"]
    except Exception as e:
        print("PhoneCam restore:", e)
    _st.update(rendering=False, render_done=None, render_saved=None)
    if data:
        _send_file_async(data, {"type": "file", "kind": "video" if kind == "anim" else "image",
                                "name": name, "size": len(data),
                                "seconds": round(time.time() - _st["render_t0"], 1)})
    else:
        _st["render_state"] = "cancel" if status == "cancel" else "error: no file"


def _render_previz():
    """Превиз для ИИ-видео: быстрый рендер вьюпорта через камеру, ~720p, контрастно, MP4 на телефон."""
    if _st["rendering"]:
        return
    sc = bpy.context.scene
    r = sc.render
    ims = r.image_settings
    vs = sc.view_settings
    areas = list(_view_areas())
    if not areas:
        _st["render_state"] = "error: no 3D view"
        return
    win, area = areas[0]
    space = area.spaces[0]
    r3 = space.region_3d
    saved = dict(filepath=r.filepath, pct=r.resolution_percentage, rx=r.resolution_x, ry=r.resolution_y, fmt=ims.file_format,
                 media=getattr(ims, "media_type", None), ff_format=r.ffmpeg.format, ff_codec=r.ffmpeg.codec,
                 ff_crf=r.ffmpeg.constant_rate_factor, ff_audio=r.ffmpeg.audio_codec, cam=sc.camera,
                 persp=r3.view_perspective, look=vs.look, overlays=space.overlay.show_overlays)
    _st.update(rendering=True, render_state="rendering", render_t0=time.time())
    path = None
    try:
        cam = _cam()
        if cam is not None:
            sc.camera = cam
        rx, ry = r.resolution_x, r.resolution_y
        k = min(1.0, 1280.0 / max(1, rx, ry))
        r.resolution_x = max(2, int(rx * k) // 2 * 2)   # H.264 требует чётные стороны
        r.resolution_y = max(2, int(ry * k) // 2 * 2)
        r.resolution_percentage = 100
        if hasattr(ims, "media_type"):
            ims.media_type = 'VIDEO'
        ims.file_format = 'FFMPEG'
        r.ffmpeg.format = 'MPEG4'
        r.ffmpeg.codec = 'H264'
        r.ffmpeg.constant_rate_factor = 'HIGH'
        r.ffmpeg.audio_codec = 'NONE'
        for f in os.listdir(TMP):
            if f.startswith("phonecam_previz"):
                try:
                    os.remove(os.path.join(TMP, f))
                except OSError:
                    pass
        r.filepath = os.path.join(TMP, "phonecam_previz_")
        for look in ("AgX - High Contrast", "AgX - Medium High Contrast", "High Contrast"):
            try:
                vs.look = look
                break
            except Exception:
                continue
        r3.view_perspective = 'CAMERA'
        space.overlay.show_overlays = False   # чистая картинка без сетки и иконок
        region = next((rg for rg in area.regions if rg.type == 'WINDOW'), None)
        with bpy.context.temp_override(window=win, area=area, region=region):
            bpy.ops.render.opengl(animation=True, view_context=True)
        files = sorted((f for f in os.listdir(TMP) if f.startswith("phonecam_previz") and f.endswith(".mp4")),
                       key=lambda f: os.path.getmtime(os.path.join(TMP, f)))
        if files:
            path = os.path.join(TMP, files[-1])
    except Exception as e:
        print("PhoneCam previz:", e)
        _st["render_state"] = "error: %s" % e
    finally:
        try:
            if saved["media"] is not None:
                ims.media_type = saved["media"]
            ims.file_format = saved["fmt"]
            r.ffmpeg.format, r.ffmpeg.codec = saved["ff_format"], saved["ff_codec"]
            r.ffmpeg.constant_rate_factor, r.ffmpeg.audio_codec = saved["ff_crf"], saved["ff_audio"]
            r.filepath, r.resolution_percentage = saved["filepath"], saved["pct"]
            r.resolution_x, r.resolution_y = saved["rx"], saved["ry"]
            vs.look = saved["look"]
            r3.view_perspective = saved["persp"]
            space.overlay.show_overlays = saved["overlays"]
            if saved["cam"] is not None:
                sc.camera = saved["cam"]
        except Exception as e:
            print("PhoneCam previz restore:", e)
        _st["rendering"] = False
    if path:
        with open(path, "rb") as fh:
            data = fh.read()
        _send_file_async(data, {"type": "file", "kind": "video",
                                "name": "CamMoves3D_previz_%s.mp4" % time.strftime("%Y%m%d_%H%M%S"),
                                "size": len(data), "seconds": round(time.time() - _st["render_t0"], 1)})
    elif not _st["render_state"].startswith("error"):
        _st["render_state"] = "error: no file"


# ================================================================ пресеты, высота, дом, фокус
PRESETS = {
    # имя: (сглаживание поворота, сглаживание движения, чувствительность, без крена, без высоты, только поворот)
    "raw":       (0.0,  0.0,  1.0, False, False, False),
    "handheld":  (0.15, 0.15, 1.0, False, False, False),
    "dolly":     (0.7,  0.7,  0.8, True,  True,  False),
    "crane":     (0.6,  0.6,  0.8, True,  False, False),
    "cinematic": (0.75, 0.75, 0.8, True,  False, False),
    "tripod":    (0.5,  0.0,  1.0, True,  False, True),
}


def _apply_preset(name):
    v = PRESETS.get(name)
    if not v:
        return
    p = _props()
    p.smoothing, p.pos_smoothing, p.sensitivity, p.lock_roll, p.lock_height, p.lock_position = v
    p.motion_preset = name
    _st["recenter"] = True


def _set_home(source):
    cam = _cam()
    if cam is None:
        return
    if source == "cursor":
        sc = bpy.context.scene
        _st["home"] = Matrix.LocRotScale(sc.cursor.location.copy(), cam.matrix_world.to_quaternion(), None)
    else:
        _st["home"] = cam.matrix_world.copy()


def _view_point_ray(cam, x, y):
    """Луч из камеры через точку кадра (x, y от 0 до 1, y — сверху вниз)."""
    sc = bpy.context.scene
    tr, br, bl, tl = [Vector(v) for v in cam.data.view_frame(scene=sc)]
    local = tl + (tr - tl) * x + (bl - tl) * y
    mw = cam.matrix_world
    origin = mw.to_translation()
    d = (mw @ local) - origin
    return origin, d.normalized()


def _ray_distance(cam, x=0.5, y=0.5):
    sc = bpy.context.scene
    dg = bpy.context.evaluated_depsgraph_get()
    origin, d = _view_point_ray(cam, x, y)
    hit, loc, *_ = sc.ray_cast(dg, origin, d)
    if not hit:
        return None
    fwd = cam.matrix_world.to_3x3() @ Vector((0.0, 0.0, -1.0))
    return max(0.05, (loc - origin).dot(fwd.normalized()))


def _autofocus_tick(now):
    if not _st["autofocus"] or now - _st["last_af"] < 0.1:
        return
    _st["last_af"] = now
    cam = _cam()
    if cam is None or not cam.data.dof.use_dof:
        return
    dist = _ray_distance(cam)
    if dist is not None:
        cur = cam.data.dof.focus_distance
        cam.data.dof.focus_object = None
        cam.data.dof.focus_distance = cur + (dist - cur) * 0.35   # плавный перевод фокуса


# ================================================================ QR-код подключения
_previews = None


def _qr_payload(p):
    name = socket.gethostname().split(".")[0]
    q = "phonecam://connect?h=%s&p=%d&n=%s" % (local_ip(), p.port, name)
    if p.pin:
        q += "&k=%s" % p.pin
    return q


def _qr_icon(p):
    """Иконка с QR-кодом для панели (пересоздаётся при смене IP/порта/PIN)."""
    global _previews
    key = _qr_payload(p)
    if key == _st["qr_key"] and _previews is not None and "qr" in _previews:
        return _previews["qr"].icon_id
    try:
        import qrcode
        path = os.path.join(TMP, "phonecam_qr.png")
        qrcode.make(key, box_size=8, border=2).save(path)
        if _previews is not None:
            bpy.utils.previews.remove(_previews)
        _previews = bpy.utils.previews.new()
        _previews.load("qr", path, 'IMAGE', force_reload=True)
        _st["qr_key"] = key
        return _previews["qr"].icon_id
    except Exception as e:
        print("PhoneCam QR:", e)
        return 0


# ================================================================ свои регуляторы/кнопки
def _custom_slots(p):
    return [(p.c1_obj, p.c1_path, p.c1_min, p.c1_max, p.c1_name),
            (p.c2_obj, p.c2_path, p.c2_min, p.c2_max, p.c2_name)]


def _button_slots(p):
    return [(p.b1_text, p.b1_name), (p.b2_text, p.b2_name),
            (p.b3_text, p.b3_name), (p.b4_text, p.b4_name)]


def _resolve_set(obj, path, value):
    if "." in path:
        head, attr = path.rsplit(".", 1)
        target = obj.path_resolve(head)
    else:
        target, attr = obj, path
    setattr(target, attr, value)


# ================================================================ команды
def _new_camera():
    cam = _cam()
    if cam is None:
        return
    sc = bpy.context.scene
    c = cam.copy()
    c.data = cam.data.copy()
    c.animation_data_clear()
    c.data.animation_data_clear()
    for col in cam.users_collection:
        col.objects.link(c)
    _props().camera = c
    sc.camera = c
    _st["home"] = c.matrix_world.copy()
    _st["recenter"] = True


def _revert_camera():
    cam = _cam()
    if cam is None or _st["home"] is None:
        return
    _set_world(cam, _st["home"])
    _st["joy_tilt"] = 0.0
    _st["recenter"] = True


def _cmd(msg):
    c = msg.get("cmd")
    sc = bpy.context.scene
    p = _props()
    if c == "rec_start":
        _start_rec(bool(msg.get("from_current")), bool(msg.get("loop")))
    elif c == "rec_stop":
        _st["rec_loop"] = False
        _stop_rec()
    elif c == "play":
        _play(True)
    elif c == "stop":
        _st["rec_loop"] = False
        _stop_rec()
        _play(False)
    elif c == "to_start":
        _play(False)
        sc.frame_set(sc.frame_start)
    elif c == "recenter":
        _st["recenter"] = True
    elif c == "level":
        cam = _cam()
        if cam:
            _level_camera(cam)
        _st["recenter"] = True
    elif c == "next_camera":
        cams = [o for o in sc.objects if o.type == 'CAMERA']
        if cams:
            cur = _cam()
            i = cams.index(cur) if cur in cams else -1
            nxt = cams[(i + 1) % len(cams)]
            p.camera = nxt
            sc.camera = nxt
            _st["home"] = nxt.matrix_world.copy()
            _st["recenter"] = True
    elif c == "new_camera":
        _new_camera()
    elif c == "revert":
        _revert_camera()
    elif c == "dolly":
        on = bool(msg.get("on"))
        cam = _cam()
        if on and cam:
            _st["dolly_f0"] = cam.data.lens
            tgt = p.dolly_target
            _st["dolly_d0"] = ((tgt.matrix_world.to_translation() - cam.matrix_world.to_translation()).length
                               if tgt is not None else p.dolly_distance)
        _st["dolly"] = on
    elif c == "set":
        for key in ("scale", "smoothing", "pos_smoothing", "sensitivity"):
            if key in msg:
                try:
                    setattr(p, key, float(msg[key]))
                except Exception:
                    pass
        if "stream" in msg:
            p.stream = bool(msg["stream"])
        if "stream_fps" in msg:
            p.stream_fps = max(2, min(60, int(msg["stream_fps"])))
        if "stream_width" in msg:
            p.stream_width = max(240, min(1280, int(msg["stream_width"])))
        if "free_view" in msg:
            p.always_camera_view = not bool(msg["free_view"])
        if "joy_rot_speed" in msg:
            _st["joy_rot_speed"] = float(msg["joy_rot_speed"])
        if "joy_move_speed" in msg:
            _st["joy_move_speed"] = float(msg["joy_move_speed"])
        if "joy_height_speed" in msg:
            _st["joy_height_speed"] = float(msg["joy_height_speed"])
    elif c == "orbit":
        if msg.get("on"):
            _orbit_start(msg.get("target", ""))
        else:
            _st["orbit"] = False
            _st["recenter"] = True
    elif c == "render":
        kind = msg.get("kind")
        if kind == "previz":
            _render_previz()
        else:
            _render_start("anim" if kind == "anim" else "still", int(msg.get("scale", 100)))
    elif c == "preset":
        _apply_preset(str(msg.get("name", "")))
    elif c == "set_home":
        _set_home(str(msg.get("source", "camera")))
    elif c == "go_home":
        _revert_camera()
    elif c == "dof":
        cam = _cam()
        if cam:
            dof = cam.data.dof
            if "on" in msg:
                dof.use_dof = bool(msg["on"])
            if "fstop" in msg:
                dof.aperture_fstop = max(0.5, float(msg["fstop"]))
            if "dist" in msg:
                dof.focus_object = None
                dof.focus_distance = max(0.05, float(msg["dist"]))
                _st["autofocus"] = False
            if "auto" in msg:
                _st["autofocus"] = bool(msg["auto"])
    elif c == "focus_at":
        cam = _cam()
        if cam:
            dist = _ray_distance(cam, float(msg.get("x", 0.5)), float(msg.get("y", 0.5)))
            if dist is not None:
                cam.data.dof.use_dof = True
                cam.data.dof.focus_object = None
                cam.data.dof.focus_distance = dist
                _st["autofocus"] = False
    elif c == "set_aspect":
        w, h = int(msg.get("w", 1920)), int(msg.get("h", 1080))
        sc.render.resolution_x, sc.render.resolution_y = max(16, w), max(16, h)
    elif c == "take_smooth":
        _take_smooth(msg.get("name") or _active_take_name(), msg.get("amount", 0.0), msg.get("what", "all"))
    elif c == "ghost":
        _ghost_set(msg.get("on", True), msg.get("name"))
    elif c == "describe":
        nm = msg.get("name") or _active_take_name() or (_take_actions()[-1].name if _take_actions() else "")
        res = _describe_take(nm) if nm else None
        _out_json(res or {"type": "prompt", "take": "", "en": "", "ru": ""})
    elif c == "take_comp":
        nm = _take_comp(msg.get("parts", []), msg.get("blend", 12))
        if nm:
            _st["toast"] = nm
    elif c == "take_speed":
        nm = _take_speed(msg.get("name") or _active_take_name(), msg.get("factor", 1.0), msg.get("shape", "even"))
        if nm:
            _st["toast"] = nm
    elif c == "compare":
        _compare_set(msg.get("on", False), msg.get("a", ""), msg.get("b", ""))
    elif c == "note":
        _add_note(msg.get("text", ""), msg.get("frame", sc.frame_current))
    elif c == "beat_markers":
        _beat_markers(msg.get("frames", []))
    elif c == "take_select":
        cam = _cam()
        name = msg.get("name")
        act = bpy.data.actions.get(name) if name else None
        if cam:
            _assign_action(cam, act)
            lens_act = bpy.data.actions.get(name + "_lens") if name else None
            _assign_action(cam.data, lens_act or act)
            sc.frame_set(sc.frame_start)
    elif c == "take_delete":
        name = msg.get("name", "")
        for nm in (name, name + "_lens"):
            a = bpy.data.actions.get(nm)
            if a is not None:
                bpy.data.actions.remove(a)
    elif c == "take_rename":
        a = bpy.data.actions.get(msg.get("name", ""))
        new = str(msg.get("new", "")).strip()
        if a is not None and new:
            a.name = "PhoneCam_Take_" + new if not new.startswith("PhoneCam_Take_") else new
    elif c == "custom":
        slots = _custom_slots(p)
        i = int(msg.get("i", -1))
        if 0 <= i < len(slots):
            obj, path, lo, hi, _ = slots[i]
            if obj and path:
                v = lo + (hi - lo) * min(1.0, max(0.0, float(msg.get("v", 0.0))))
                try:
                    _resolve_set(obj, path, v)
                except Exception as e:
                    print("PhoneCam custom:", e)
    elif c == "button":
        slots = _button_slots(p)
        i = int(msg.get("i", -1))
        if 0 <= i < len(slots) and slots[i][0] is not None:
            try:
                exec(compile(slots[i][0].as_string(), slots[i][0].name, "exec"),
                     {"bpy": bpy, "__name__": "__phonecam__"})
            except Exception as e:
                print("PhoneCam button:", e)


def _active_take_name():
    cam = _cam()
    ad = cam.animation_data if cam else None
    if ad and ad.action and ad.action.name.startswith("PhoneCam_Take_"):
        return ad.action.name
    return ""


def _status():
    sc = bpy.context.scene
    cam = _cam()
    p = _props()
    customs = []
    for obj, path, lo, hi, name in _custom_slots(p):
        if obj and path:
            try:
                v = float(obj.path_resolve(path))
            except Exception:
                v = lo
            customs.append({"name": name or path, "v": 0.0 if hi == lo else max(0.0, min(1.0, (v - lo) / (hi - lo)))})
    active = ""
    if cam and cam.animation_data and cam.animation_data.action:
        active = cam.animation_data.action.name
    return {
        "type": "status", "auth": True,
        "frame": sc.frame_current, "start": sc.frame_start, "end": sc.frame_end,
        "fps": sc.render.fps / sc.render.fps_base,
        "playing": _is_playing(), "rec": _st["recording"], "take": _st["take"], "loop": _st["rec_loop"],
        "cam": cam.name if cam else "", "lens": cam.data.lens if cam else 0,
        "cams": [o.name for o in sc.objects if o.type == 'CAMERA'],
        "markers": [[m.frame, m.name] for m in sorted(sc.timeline_markers, key=lambda m: m.frame)],
        "dolly": _st["dolly"], "stream": p.stream, "stream_fps_real": round(_st["fps_meas"], 1),
        "customs": customs,
        "buttons": [name or (txt.name if txt else "") for txt, name in _button_slots(p) if txt is not None],
        "takes": [a.name for a in _take_actions()], "active_take": active,
        "take_smooth": float(bpy.data.actions[active].get("pc_smooth", 0.0)) if active in bpy.data.actions else 0.0,
        "ghost": _st["ghost_on"],
        "compare": _st["compare"], "compare_a": _st["compare_a"], "compare_b": _st["compare_b"],
        "new_take": _st.get("toast", ""),
        "aspect": sc.render.resolution_x / max(1, sc.render.resolution_y),
        "route": _st["route"], "holds": _st["holds"], "net_warn": _net_warn(),
        "orbit": _st["orbit"], "orbit_target": _st["orbit_target"],
        "render_state": _st["render_state"], "rendering": _st["rendering"],
        "dof": bool(cam and cam.data.dof.use_dof), "fstop": cam.data.dof.aperture_fstop if cam else 2.8,
        "focus_dist": cam.data.dof.focus_distance if cam else 10.0, "autofocus": _st["autofocus"],
        "preset": p.motion_preset, "free_view": not p.always_camera_view,
        "objects": _orbit_candidates(),
    }


_cand_cache = {"t": 0.0, "list": []}


def _orbit_candidates():
    now = time.time()
    if now - _cand_cache["t"] > 2.0:
        sc = bpy.context.scene
        _cand_cache["list"] = sorted(o.name for o in sc.objects
                                     if o.type in {'MESH', 'EMPTY', 'CURVE', 'ARMATURE'} and o.visible_get())[:60]
        _cand_cache["t"] = now
    return _cand_cache["list"]


# ================================================================ картинка на телефон
def _draw_stream():
    sc = bpy.context.scene
    if not hasattr(sc, "phonecam"):
        return
    p = sc.phonecam
    if not (p.stream and _st["running"] and _st["authed"]) or _st["rendering"]:
        return
    now = time.time()
    if now - _st["last_packet"] > 2.0:
        return
    # расписание: кадр, если до срока меньше половины такта отрисовки (иначе при отрисовке
    # чуть чаще цели кадр уходит через раз — вдвое реже нужного)
    period = 1.0 / max(1, p.stream_fps)
    dt = min(0.1, now - _st.get("last_draw", now))
    _st["last_draw"] = now
    nxt = _st.get("next_frame", 0.0)
    if now < nxt - 0.5 * dt:
        return
    cam = _cam()
    if cam is None:
        return
    _st["next_frame"] = max(nxt + period, now - 0.5 * period)
    _st["last_frame"] = now
    try:
        ctx = bpy.context
        W = int(p.stream_width)
        H = max(16, int(round(W * sc.render.resolution_y / max(1, sc.render.resolution_x))))
        H -= H % 2
        if _st["off_size"] != (W, H) or _st["off"][0] is None:
            for o in _st["off"]:
                if o is not None:
                    o.free()
            _st["off"] = [gpu.types.GPUOffScreen(W, H), gpu.types.GPUOffScreen(W, H)]
            _st["off_ready"] = [False, False]
            _st["off_size"] = (W, H)
        i = _st["off_i"]
        cur, prev = _st["off"][i], _st["off"][1 - i]
        dg = ctx.evaluated_depsgraph_get()
        ce = cam.evaluated_get(dg)
        if _st["compare"] and bpy.data.objects.get(CMP) is not None:
            _draw_compare(sc, ctx, dg, ce, W, H)
            return
        cur.draw_view3d(sc, ctx.view_layer, ctx.space_data, ctx.region,
                        ce.matrix_world.inverted(), ce.calc_matrix_camera(dg, x=W, y=H),
                        do_color_management=True)
        _st["off_ready"][i] = True
        _st["off_i"] = 1 - i
        # Кадр не читаем сразу: чтение с видеокарты заставляет ждать, пока она закончит ВСЁ (вьюпорт и т.д.),
        # это ~12 мс на кадр и предпросмотр падал до 12–30 к/с. Читаем в начале следующей отрисовки
        # (_read_stream), когда видеокарта уже свободна, — ~60 к/с.
        _st["read_pending"] = (cur, W, H)
    except Exception as e:
        print("PhoneCam stream:", e)


def _read_stream():
    job = _st.get("read_pending")
    if job is None:
        return
    _st["read_pending"] = None
    off, W, H = job
    try:
        if _st["off_size"] != (W, H) or off not in _st["off"]:
            return
        buf = off.texture_color.read()
        try:
            arr = np.frombuffer(buf, dtype=np.uint8)
        except Exception:
            arr = np.array(buf, dtype=np.uint8).ravel()
        if HAVE_PIL:
            with _st["enc_cv"]:
                _st["enc_job"] = (arr.tobytes(), W, H)
                _st["enc_cv"].notify()
        else:
            _fallback_encode(arr, W, H)
    except Exception as e:
        print("PhoneCam stream read:", e)


def _draw_compare(sc, ctx, dg, ce, W, H):
    """Два дубля рядом: A — основная камера, B — копия по второму дублю."""
    w2, h2 = (W // 2) & ~1, (H // 2) & ~1
    if _st.get("cmp_size") != (w2, h2):
        for k in ("cmp_off_a", "cmp_off_b"):
            if _st.get(k) is not None:
                _st[k].free()
        _st["cmp_off_a"], _st["cmp_off_b"] = gpu.types.GPUOffScreen(w2, h2), gpu.types.GPUOffScreen(w2, h2)
        _st["cmp_size"] = (w2, h2)
    ob = bpy.data.objects[CMP]
    pose = _take_pose(_st["compare_b"], sc.frame_current)
    if pose is None:
        return
    loc, q, lens = pose
    ob.matrix_world = Matrix.Translation(loc) @ q.to_matrix().to_4x4()
    ob.data.lens = lens
    arrs = []
    for off, view, proj in ((_st["cmp_off_a"], ce.matrix_world.inverted(), ce.calc_matrix_camera(dg, x=w2, y=h2)),
                            (_st["cmp_off_b"], ob.matrix_world.inverted(), ob.calc_matrix_camera(dg, x=w2, y=h2))):
        off.draw_view3d(sc, ctx.view_layer, ctx.space_data, ctx.region, view, proj, do_color_management=True)
        buf = off.texture_color.read()
        try:
            a = np.frombuffer(buf, dtype=np.uint8)
        except Exception:
            a = np.array(buf, dtype=np.uint8).ravel()
        arrs.append(a.reshape(h2, w2, 4))
    if h2 >= w2:     # вертикальный кадр — рядом
        sep = np.full((h2, 4, 4), 255, np.uint8); sep[..., 0] = 200; sep[..., 2] = 50
        img = np.concatenate([arrs[0], sep, arrs[1]], axis=1)
    else:            # горизонтальный — друг под другом (строки снизу вверх)
        sep = np.full((4, w2, 4), 255, np.uint8); sep[..., 0] = 200; sep[..., 2] = 50
        img = np.concatenate([arrs[1], sep, arrs[0]], axis=0)
    img = np.ascontiguousarray(img)
    hh, ww = img.shape[0], img.shape[1]
    if HAVE_PIL:
        with _st["enc_cv"]:
            _st["enc_job"] = (img.tobytes(), ww, hh)
            _st["enc_cv"].notify()
    else:
        _fallback_encode(img.ravel(), ww, hh)


def _fallback_encode(arr, W, H):
    img = bpy.data.images.get("_phonecam_stream")
    if img is None or tuple(img.size) != (W, H):
        if img is not None:
            bpy.data.images.remove(img)
        img = bpy.data.images.new("_phonecam_stream", W, H, alpha=False)
    img.pixels.foreach_set(arr.astype(np.float32) * (1.0 / 255.0))
    img.file_format = 'JPEG'
    img.save(filepath=JPEG_TMP, quality=int(_st["jpeg_q"]))
    with open(JPEG_TMP, "rb") as fh:
        _send_image(fh.read())


# ================================================================ Bonjour
def _bonjour_start(port):
    _bonjour_stop()
    name = "CamMoves3D " + socket.gethostname().split(".")[0]
    if sys.platform == "darwin" and not os.environ.get("CAMMOVES_MDNS"):
        try:
            _st["bonjour"] = subprocess.Popen(["dns-sd", "-R", name, SERVICE_TYPE, "local", str(port)],
                                              stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
        except Exception as e:
            print("PhoneCam bonjour:", e)
        return
    try:   # Windows / Linux: свой маячок mDNS, без Bonjour от Apple и без сторонних пакетов
        from . import mdns
        _st["bonjour"] = ("mdns", mdns.Responder(name, SERVICE_TYPE, int(port), local_ip()).start(), None)
    except Exception as e:
        print("PhoneCam mdns:", e)


def _bonjour_stop():
    pr = _st.get("bonjour")
    if pr is not None:
        try:
            if isinstance(pr, tuple):
                pr[1].stop()
            else:
                pr.terminate()
        except Exception:
            pass
    _st["bonjour"] = None


# ================================================================ главный цикл
def _tick():
    if not _st["running"]:
        return None
    p = _props()
    _st["usb_enabled"] = p.usb
    if p.pin != _st["box_pin"]:
        _st["box_pin"] = p.pin
        _st["box"] = crypto.Box(p.pin) if p.pin else None
        _st["authed"] = False

    while _st["cmd_q"]:
        try:
            _cmd(_st["cmd_q"].popleft())
        except Exception as e:
            print("PhoneCam cmd:", e)

    now = time.time()
    dt = min(0.1, now - _st["last_tick"]) if _st["last_tick"] else 0.0
    _st["last_tick"] = now
    _integrate_joy(dt)

    n = 0
    while _st["pose_q"]:
        msg = _st["pose_q"].popleft()
        n += 1
        # без записи достаточно последней позы; сообщения о потере трекинга не пропускаем
        if not _st["recording"] and _st["pose_q"] and n < 400 and msg.get("ok", True):
            continue
        try:
            _apply_pose(msg)
        except Exception as e:
            print("PhoneCam pose:", e)

    if _st["render_done"] is not None:
        _render_finish()
    _autofocus_tick(now)
    if _st["restart_rec"]:
        _st["restart_rec"] = False
        _start_rec(from_current=False, loop=True)
    if _st["stop_playback"]:
        _st["stop_playback"] = False
        _play(False)

    alive = now - _st["last_packet"] < 1.0
    if alive and p.stream:
        _lite_on(bpy.context.scene)
    elif _st.get("lite_saved") is not None and now - _st["last_packet"] > 3.0:
        _lite_off()          # телефон отключился — вернуть обычное качество вьюпорта
    if alive and p.always_camera_view and now - _st["last_view_fix"] > 0.5:
        _st["last_view_fix"] = now
        for _w, area in _view_areas():
            r3 = area.spaces[0].region_3d
            if r3 and r3.view_perspective != 'CAMERA':
                r3.view_perspective = 'CAMERA'
    if alive and p.stream:
        for _w, area in _view_areas():
            area.tag_redraw()
            break
    if _st["authed"] and now - _st["last_status"] > 0.1:
        _st["last_status"] = now
        _out_json(_status())
    return 1.0 / 240.0


# ================================================================ UI
def _poll_cam(self, obj):
    return obj.type == 'CAMERA'


class PhoneCamProps(bpy.types.PropertyGroup):
    pro: bpy.props.BoolProperty(name="Pro mode", default=False)
    camera: bpy.props.PointerProperty(name="Camera", type=bpy.types.Object, poll=_poll_cam)
    port: bpy.props.IntProperty(name="Port", default=DEFAULT_PORT, min=1024, max=65535)
    usb: bpy.props.BoolProperty(name="USB cable connection", default=True,
                                description="If the iPhone is connected by cable, data goes over it instead of Wi-Fi")
    always_camera_view: bpy.props.BoolProperty(name="Always look through camera", default=True)
    scale: bpy.props.FloatProperty(name="Motion scale", default=1.0, min=0.01, max=1000.0)
    smoothing: bpy.props.FloatProperty(name="Rotation smoothing", default=0.3, min=0.0, max=0.95)
    pos_smoothing: bpy.props.FloatProperty(name="Position smoothing", default=0.3, min=0.0, max=0.95)
    sensitivity: bpy.props.FloatProperty(name="Rotation sensitivity", default=1.0, min=0.1, max=3.0)
    lock_position: bpy.props.BoolProperty(name="Rotation only", default=False)
    lock_roll: bpy.props.BoolProperty(name="No roll", default=False)
    lock_height: bpy.props.BoolProperty(name="Lock height", default=False,
                                        description="Camera does not move up or down (like a dolly)")
    motion_preset: bpy.props.StringProperty(name="Preset", default="")
    stream: bpy.props.BoolProperty(name="Stream to phone", default=True)
    stream_fps: bpy.props.IntProperty(name="FPS", default=30, min=2, max=60)
    stream_width: bpy.props.IntProperty(name="Width", default=640, min=240, max=1280)
    pin: bpy.props.StringProperty(name="PIN", default="", maxlen=12,
                                  description="Empty = no protection. Otherwise the link is encrypted (AES) and the phone enters this code")
    dolly_distance: bpy.props.FloatProperty(name="Distance", default=5.0, min=0.1, max=1000.0)
    dolly_target: bpy.props.PointerProperty(name="Object", type=bpy.types.Object)
    c1_name: bpy.props.StringProperty(name="Name", default="")
    c1_obj: bpy.props.PointerProperty(name="Object", type=bpy.types.Object)
    c1_path: bpy.props.StringProperty(name="Property", default="", description="E.g. data.energy or location.z")
    c1_min: bpy.props.FloatProperty(name="Min", default=0.0)
    c1_max: bpy.props.FloatProperty(name="Max", default=1.0)
    c2_name: bpy.props.StringProperty(name="Name", default="")
    c2_obj: bpy.props.PointerProperty(name="Object", type=bpy.types.Object)
    c2_path: bpy.props.StringProperty(name="Property", default="")
    c2_min: bpy.props.FloatProperty(name="Min", default=0.0)
    c2_max: bpy.props.FloatProperty(name="Max", default=1.0)
    b1_name: bpy.props.StringProperty(name="Name", default="")
    b1_text: bpy.props.PointerProperty(name="Script", type=bpy.types.Text)
    b2_name: bpy.props.StringProperty(name="Name", default="")
    b2_text: bpy.props.PointerProperty(name="Script", type=bpy.types.Text)
    b3_name: bpy.props.StringProperty(name="Name", default="")
    b3_text: bpy.props.PointerProperty(name="Script", type=bpy.types.Text)
    b4_name: bpy.props.StringProperty(name="Name", default="")
    b4_text: bpy.props.PointerProperty(name="Script", type=bpy.types.Text)


def _lite_on(scene):
    """Лёгкий режим на время съёмки: сглаживание вьюпорта Eevee в 1 проход вместо 16.
    При движении камеры каждый кадр всё равно рисуется заново, а 16 проходов только отнимают время:
    предпросмотр на телефоне был ~22 к/с, с 1 проходом ~48 (в Solid ~60). При Stop возвращаем как было."""
    try:
        if _st.get("lite_saved") is None and hasattr(scene, "eevee"):
            _st["lite_saved"] = (scene.name, scene.eevee.taa_samples)
            scene.eevee.taa_samples = 1
    except Exception as e:
        print("PhoneCam lite:", e)


def _lite_off():
    sv = _st.get("lite_saved")
    _st["lite_saved"] = None
    if sv is None:
        return
    try:
        sc = bpy.data.scenes.get(sv[0])
        if sc is not None:
            sc.eevee.taa_samples = sv[1]
    except Exception as e:
        print("PhoneCam lite:", e)


def _startup(context):
    p = context.scene.phonecam
    s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    s.setsockopt(socket.SOL_SOCKET, socket.SO_SNDBUF, 4 * 1024 * 1024)
    s.setsockopt(socket.SOL_SOCKET, socket.SO_RCVBUF, 1024 * 1024)
    s.bind(("0.0.0.0", p.port))
    s.settimeout(0.2)
    _st.update(udp=s, running=True, recenter=True, addr=None, authed=False, last_tick=0.0,
               box=crypto.Box(p.pin) if p.pin else None, box_pin=p.pin, fps_t=time.time())
    cam = _cam()
    _st["home"] = cam.matrix_world.copy() if cam else None
    threads = [threading.Thread(target=_udp_loop, args=(s,), daemon=True),
               threading.Thread(target=_usb_loop, daemon=True)]
    if HAVE_PIL:
        threads.append(threading.Thread(target=_encoder_loop, daemon=True))
    for t in threads:
        t.start()
    _st["threads"] = threads
    _bonjour_start(p.port)
    # лёгкий режим включается в _tick, только пока телефон на связи (сервер может работать в фоне)
    if _st["draw_handle"] is None:
        _st["draw_handle"] = bpy.types.SpaceView3D.draw_handler_add(_draw_stream, (), 'WINDOW', 'POST_PIXEL')
        _st["read_handle"] = bpy.types.SpaceView3D.draw_handler_add(_read_stream, (), 'WINDOW', 'PRE_VIEW')
    if not bpy.app.timers.is_registered(_tick):
        bpy.app.timers.register(_tick, first_interval=0.05, persistent=True)


def _shutdown():
    if _st["recording"]:
        _st["rec_loop"] = False
        _stop_rec()
    _st["running"] = False
    with _st["enc_cv"]:
        _st["enc_cv"].notify_all()
    for key in ("udp", "tcp"):
        s = _st.get(key)
        if s is not None:
            try:
                s.close()
            except Exception:
                pass
            _st[key] = None
    _bonjour_stop()
    _lite_off()
    if _st["draw_handle"] is not None:
        try:
            bpy.types.SpaceView3D.draw_handler_remove(_st["draw_handle"], 'WINDOW')
        except Exception:
            pass
        _st["draw_handle"] = None
    if _st.get("read_handle") is not None:
        try:
            bpy.types.SpaceView3D.draw_handler_remove(_st["read_handle"], 'WINDOW')
        except Exception:
            pass
        _st["read_handle"] = None
    _st["read_pending"] = None
    for o in _st["off"]:
        if o is not None:
            try:
                o.free()
            except Exception:
                pass
    _st["off"] = [None, None]
    _st["off_size"] = (0, 0)
    img = bpy.data.images.get("_phonecam_stream")
    if img is not None:
        bpy.data.images.remove(img)
    _st["authed"] = False


class PHONECAM_OT_start(bpy.types.Operator):
    bl_idname = "phonecam.start"
    bl_label = "Start"

    def execute(self, context):
        _st["user_stopped"] = False
        if _st["running"]:
            return {'FINISHED'}
        try:
            _startup(context)
        except OSError as e:
            self.report({'ERROR'}, "Could not open port: %s" % e)
            _shutdown()
            return {'CANCELLED'}
        return {'FINISHED'}


class PHONECAM_OT_stop(bpy.types.Operator):
    bl_idname = "phonecam.stop"
    bl_label = "Stop"

    def execute(self, context):
        _st["user_stopped"] = True     # не включать снова автоматически до перезапуска Blender
        _shutdown()
        return {'FINISHED'}


class PHONECAM_OT_recenter(bpy.types.Operator):
    bl_idname = "phonecam.recenter"
    bl_label = "Align to phone"
    bl_description = "Camera faces where the phone is pointing now (horizontally)"

    def execute(self, context):
        _st["recenter"] = True
        return {'FINISHED'}


class PHONECAM_OT_level(bpy.types.Operator):
    bl_idname = "phonecam.level"
    bl_label = "Level camera"

    def execute(self, context):
        cam = _cam()
        if cam is not None:
            _level_camera(cam)
            _st["recenter"] = True
        return {'FINISHED'}


class PHONECAM_OT_new_camera(bpy.types.Operator):
    bl_idname = "phonecam.new_camera"
    bl_label = "New camera from here"

    def execute(self, context):
        _new_camera()
        return {'FINISHED'}


class PHONECAM_OT_revert(bpy.types.Operator):
    bl_idname = "phonecam.revert"
    bl_label = "Home"

    def execute(self, context):
        _revert_camera()
        return {'FINISHED'}


class PHONECAM_OT_home_cursor(bpy.types.Operator):
    bl_idname = "phonecam.home_cursor"
    bl_label = "Home = 3D cursor"
    bl_description = "Home point: the camera returns to the 3D cursor with the current direction"

    def execute(self, context):
        _set_home("cursor")
        return {'FINISHED'}


class PHONECAM_OT_home_here(bpy.types.Operator):
    bl_idname = "phonecam.home_here"
    bl_label = "Home = here"

    def execute(self, context):
        _set_home("camera")
        return {'FINISHED'}


class PHONECAM_PT_panel(bpy.types.Panel):
    bl_label = "CamMoves3D"
    bl_space_type = 'VIEW_3D'
    bl_region_type = 'UI'
    bl_category = "CamMoves3D"

    def draw(self, context):
        p = context.scene.phonecam
        L = self.layout
        L.prop(p, "pro", text="Pro" if p.pro else "Simple", toggle=True,
               icon='PREFERENCES' if p.pro else 'LIGHT')
        col = L.column()
        if _st["running"]:
            alive = time.time() - _st["last_packet"] < 1.0
            col.label(text="IP: %s   port: %d" % (local_ip(), p.port))
            if alive:
                col.label(text="Phone: connected (%s)" % (_st["route"] or "Wi-Fi"), icon='CHECKMARK')
            else:
                col.label(text="Phone: waiting…", icon='TIME')
            if _st["recording"]:
                col.label(text="● REC — take %d%s" % (_st["take"], " (loop)" if _st["rec_loop"] else ""),
                          icon='REC')
            col.operator("phonecam.stop", icon='PAUSE')
            if not alive:
                icon = _qr_icon(p)
                if icon:
                    box = col.box()
                    box.label(text="Scan with the iPhone camera:", icon='CAMERA_DATA')
                    box.template_icon(icon_value=icon, scale=8.0)
            if _st["rendering"]:
                col.label(text="Rendering for phone…", icon='RENDER_STILL')
        else:
            col.operator("phonecam.start", icon='PLAY')
        col.separator()
        col.prop(p, "camera")
        col.operator("phonecam.recenter", icon='PIVOT_CURSOR')
        col.operator("phonecam.level", icon='VIEW_CAMERA')
        col.prop(p, "always_camera_view")
        if not p.pro:
            col.prop(p, "scale")
            return

        b = L.box()
        b.label(text="Motion", icon='ORIENTATION_GIMBAL')
        b.prop(p, "scale")
        b.prop(p, "sensitivity", slider=True)
        b.prop(p, "smoothing", slider=True)
        b.prop(p, "pos_smoothing", slider=True)
        r = b.row()
        r.prop(p, "lock_position")
        r.prop(p, "lock_roll")
        b.prop(p, "lock_height")
        if _st["running"]:
            b.label(text="Tracking-loss holds: %d" % _st["holds"])

        b = L.box()
        b.label(text="Cameras & takes", icon='OUTLINER_OB_CAMERA')
        r = b.row(align=True)
        r.operator("phonecam.new_camera", icon='ADD')
        r.operator("phonecam.revert", icon='HOME')
        r = b.row(align=True)
        r.operator("phonecam.home_here", icon='PINNED')
        r.operator("phonecam.home_cursor", icon='PIVOT_CURSOR')
        b.label(text="Takes: %d" % len(_take_actions()))

        b = L.box()
        b.label(text="Stream to phone", icon='IMAGE_DATA')
        b.prop(p, "stream")
        r = b.row(align=True)
        r.prop(p, "stream_fps")
        r.prop(p, "stream_width")
        if _st["running"]:
            b.label(text="Actual: %.0f fps · %s" % (_st["fps_meas"], "Pillow" if HAVE_PIL else "slow mode"))

        b = L.box()
        b.label(text="Dolly zoom", icon='VIEW_ZOOM')
        b.prop(p, "dolly_target")
        if p.dolly_target is None:
            b.prop(p, "dolly_distance")

        b = L.box()
        b.label(text="Custom sliders on phone", icon='OPTIONS')
        for i in (1, 2):
            c = b.column(align=True)
            c.prop(p, "c%d_name" % i, text="Name %d" % i)
            c.prop(p, "c%d_obj" % i)
            c.prop(p, "c%d_path" % i)
            r = c.row(align=True)
            r.prop(p, "c%d_min" % i)
            r.prop(p, "c%d_max" % i)

        b = L.box()
        b.label(text="Custom buttons (Text Editor scripts)", icon='SCRIPT')
        for i in (1, 2, 3, 4):
            r = b.row(align=True)
            r.prop(p, "b%d_name" % i, text="")
            r.prop(p, "b%d_text" % i, text="")

        b = L.box()
        b.label(text="Connection & security", icon='LOCKED' if p.pin else 'UNLOCKED')
        b.prop(p, "usb")
        b.prop(p, "port")
        b.prop(p, "pin")
        pr = _prefs()
        if pr is not None:
            b.prop(pr, "auto_start")


class PhoneCamPrefs(bpy.types.AddonPreferences):
    bl_idname = __package__
    auto_start: bpy.props.BoolProperty(
        name="Start automatically with Blender", default=True,
        description="The server starts when Blender opens, so the iPhone connects without pressing Start")

    def draw(self, context):
        self.layout.prop(self, "auto_start")


def _prefs():
    a = bpy.context.preferences.addons.get(__package__)
    return a.preferences if a is not None else None


def _auto_start():
    """Автозапуск сервера после открытия Blender (если не выключено в настройках и не нажат Stop)."""
    try:
        pr = _prefs()
        if pr is not None and not pr.auto_start:
            return None
        if _st["running"] or _st.get("user_stopped"):
            return None
        if bpy.context.scene is None or not hasattr(bpy.context.scene, "phonecam"):
            return 1.0                       # сцена ещё не готова — попробуем через секунду
        _startup(bpy.context)
    except OSError as e:
        print("CamMoves3D autostart: port busy:", e)
        _shutdown()
    except Exception as e:
        print("CamMoves3D autostart:", e)
    return None


@bpy.app.handlers.persistent
def _on_load_auto(*_a):
    if not bpy.app.timers.is_registered(_auto_start):
        bpy.app.timers.register(_auto_start, first_interval=0.5)


_classes = (PhoneCamPrefs, PhoneCamProps, PHONECAM_OT_start, PHONECAM_OT_stop, PHONECAM_OT_recenter,
            PHONECAM_OT_level, PHONECAM_OT_new_camera, PHONECAM_OT_revert,
            PHONECAM_OT_home_cursor, PHONECAM_OT_home_here, PHONECAM_PT_panel)


def register():
    for c in _classes:
        bpy.utils.register_class(c)
    bpy.types.Scene.phonecam = bpy.props.PointerProperty(type=PhoneCamProps)
    if _on_frame not in bpy.app.handlers.frame_change_post:
        bpy.app.handlers.frame_change_post.append(_on_frame)
    if _on_render_complete not in bpy.app.handlers.render_complete:
        bpy.app.handlers.render_complete.append(_on_render_complete)
    if _on_render_cancel not in bpy.app.handlers.render_cancel:
        bpy.app.handlers.render_cancel.append(_on_render_cancel)
    if _on_load_auto not in bpy.app.handlers.load_post:
        bpy.app.handlers.load_post.append(_on_load_auto)
    if not bpy.app.background and not bpy.app.timers.is_registered(_auto_start):
        bpy.app.timers.register(_auto_start, first_interval=1.0)


def unregister():
    if _on_load_auto in bpy.app.handlers.load_post:
        bpy.app.handlers.load_post.remove(_on_load_auto)
    if bpy.app.timers.is_registered(_auto_start):
        bpy.app.timers.unregister(_auto_start)
    _shutdown()
    if bpy.app.timers.is_registered(_tick):
        bpy.app.timers.unregister(_tick)
    if _on_frame in bpy.app.handlers.frame_change_post:
        bpy.app.handlers.frame_change_post.remove(_on_frame)
    for lst, fn in ((bpy.app.handlers.render_complete, _on_render_complete),
                    (bpy.app.handlers.render_cancel, _on_render_cancel)):
        if fn in lst:
            lst.remove(fn)
    global _previews
    if _previews is not None:
        from bpy.utils import previews as _bpy_previews
        _bpy_previews.remove(_previews)
        _previews = None
    del bpy.types.Scene.phonecam
    for c in reversed(_classes):
        bpy.utils.unregister_class(c)
