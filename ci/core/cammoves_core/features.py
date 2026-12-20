"""Возможности, которые раньше были только в Blender: дубли (сглаживание, темп, склейка, сравнение, призрак),
промпт камеры, рендер на телефон, глубина резкости, заметки, ритм музыки, dolly zoom и облёт.
Общая математика живёт здесь, а программа даёт только простые «крючки» (см. host.py)."""
import json
import os
import sys
import math
import socket
import struct
import threading
import time

from . import usbmux
from .mathx import V, Q, m_to_q, m_vec

FILE_PORT = 9601
IMG_MAGIC_B = b"PCIB"            # вторая картинка для сравнения дублей (правая половина)


# ---------------------------------------------------------------- математика
def _gauss(vals, sigma):
    n = len(vals)
    if sigma < 0.3 or n < 3:
        return list(vals)
    r = int(math.ceil(sigma * 3))
    w = [math.exp(-0.5 * (k / sigma) ** 2) for k in range(-r, r + 1)]
    sw = sum(w)
    w = [x / sw for x in w]
    left = [2 * vals[0] - vals[min(n - 1, i)] for i in range(r, 0, -1)]
    right = [2 * vals[-1] - vals[max(0, n - 1 - i)] for i in range(1, r + 1)]
    pad = left + list(vals) + right
    return [sum(pad[i + j] * w[j] for j in range(len(w))) for i in range(n)]


def _fwd(m):
    return V(-m[0][2], -m[1][2], -m[2][2])          # камера смотрит по −Z


def _heading(m):
    f = _fwd(m)
    return math.atan2(f.y, f.x)


def _pitch(m):
    f = _fwd(m)
    return math.degrees(math.asin(max(-1.0, min(1.0, f.z / max(1e-9, f.length())))))


def _look_m(fwd, up=V(0, 0, 1)):
    """Матрица камеры, смотрящей вдоль fwd (−Z), верх — к up."""
    z = fwd * (-1.0 / max(1e-9, fwd.length()))
    x = V(up.y * z.z - up.z * z.y, up.z * z.x - up.x * z.z, up.x * z.y - up.y * z.x)
    if x.length() < 1e-6:
        x = V(1, 0, 0)
    x = x * (1.0 / x.length())
    y = V(z.y * x.z - z.z * x.y, z.z * x.x - z.x * x.z, z.x * x.y - z.y * x.x)
    return [[x.x, y.x, z.x], [x.y, y.y, z.y], [x.z, y.z, z.z]]


def describe(frames, fps):
    """frames: [(кадр, V, матрица, фокусное)] → промпт EN и описание RU (как в Blender-версии)."""
    if len(frames) < 3:
        return None
    path = [(f, p, m) for f, p, m, _ in frames]
    dur = (path[-1][0] - path[0][0]) / max(1.0, fps)
    lens0, lens1 = frames[0][3], frames[-1][3]
    h0 = _heading(path[0][2])
    F = V(math.cos(h0), math.sin(h0), 0)
    R = V(math.sin(h0), -math.cos(h0), 0)
    seg = [(path[i + 1][1] - path[i][1]).length() for i in range(len(path) - 1)]
    total = sum(seg)
    scale = max(total, 1e-6)

    def seg_info(a, b):
        d = path[b][1] - path[a][1]
        hh = 0.0
        for i in range(a, b):
            dh = _heading(path[i + 1][2]) - _heading(path[i][2])
            hh += (dh + math.pi) % (2 * math.pi) - math.pi
        return {"fwd": d.dot(F), "right": d.dot(R), "up": d.z, "yaw": math.degrees(hh),
                "pitch": _pitch(path[b][2]) - _pitch(path[a][2]), "len": sum(seg[a:b])}

    def classify(si):
        acts = []
        L = max(si["len"], 1e-6)
        thr = max(0.08 * scale, 0.02)
        yaw = si["yaw"]
        if abs(yaw) > 25 and abs(si["right"]) > 0.35 * L and si["right"] * yaw > 0:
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
        return [tbl[k] % int(round(v)) if "%d" in tbl[k] else tbl[k] for k, v in acts]

    n = len(path) - 1
    phases = []
    for a, b in ((0, n // 3), (n // 3, 2 * n // 3), (2 * n // 3, n)):
        acts = classify(seg_info(a, b)) if b > a else []
        keys = tuple(k for k, _ in acts[:2])
        if phases and phases[-1][0] == keys:
            prev = dict(phases[-1][1])
            for k, v in acts[:2]:
                prev[k] = prev.get(k, 0) + v
            phases[-1] = (keys, list(prev.items()))
        else:
            phases.append((keys, acts[:2]))
    phases = [ph for ph in phases if ph[0]]
    q = max(1, n // 5)
    mid_seg = seg[q:-q] if n > 2 * q else seg
    mid = sum(mid_seg) / max(1, len(mid_seg))
    ease_in = mid > 0 and sum(seg[:q]) / q < 0.6 * mid
    ease_out = mid > 0 and sum(seg[-q:]) / q < 0.6 * mid
    avg = total / max(dur, 1e-3)
    fw = [_fwd(p[2]) for p in path]
    sig = max(2.0, fps * 0.15)
    sm = list(zip(_gauss([f.x for f in fw], sig), _gauss([f.y for f in fw], sig), _gauss([f.z for f in fw], sig)))

    def ang(a, b):
        b = V(*b)
        c = a.dot(b) / max(1e-9, a.length() * b.length())
        return math.degrees(math.acos(max(-1.0, min(1.0, c))))
    jitter = sum(ang(fw[i], sm[i]) for i in range(len(fw))) / len(fw)
    p_avg = sum(_pitch(p[2]) for p in path) / len(path)
    spd_en = "very slow" if avg < 0.2 else ("slow" if avg < 0.6 else ("steady" if avg < 1.5 else "fast"))
    spd_ru = {"very slow": "очень медленный", "slow": "медленный", "steady": "ровный", "fast": "быстрый"}[spd_en]
    en_parts, ru_parts = [], []
    for i, (_, acts) in enumerate(phases):
        e = " combined with a ".join(words(acts, EN))
        r = ", одновременно ".join(words(acts, RU))
        if len(phases) > 1:
            e = ("starts with a " if i == 0 else ("then a " if i < len(phases) - 1 else "ends with a ")) + e
            r = ("сначала " if i == 0 else ("затем " if i < len(phases) - 1 else "в конце ")) + r
        en_parts.append(e)
        ru_parts.append(r)
    if not phases:
        en, ru = "Camera: static locked-off shot. ", "Камера: статичный кадр. "
    else:
        en = "Camera: %s move — %s. " % (spd_en, ", ".join(en_parts) if len(phases) > 1 else "a " + en_parts[0])
        ru = "Камера: %s темп — %s. " % (spd_ru, ", ".join(ru_parts))
    if ease_in and ease_out:
        en += "Gentle ease-in and ease-out. "; ru += "Плавный разгон и плавная остановка. "
    elif ease_in:
        en += "Gentle ease-in start. "; ru += "Плавный разгон в начале. "
    elif ease_out:
        en += "Slows down to a soft stop at the end. "; ru += "Мягко тормозит в конце. "
    if p_avg < -20:
        en += "High angle looking down. "; ru += "Верхний ракурс, взгляд сверху вниз. "
    elif p_avg > 12:
        en += "Low angle looking up. "; ru += "Нижний ракурс, взгляд снизу вверх. "
    if jitter > 0.6:
        en += "Natural handheld shake. "; ru += "Живая тряска, как с рук. "
    else:
        en += "Stabilized, gimbal-smooth motion. "; ru += "Стабилизированное движение, как на стабилизаторе. "
    if abs(lens1 - lens0) > 4:
        en += "Lens zooms from %dmm to %dmm. " % (round(lens0), round(lens1))
        ru += "Зум объектива с %d мм до %d мм. " % (round(lens0), round(lens1))
    else:
        en += "%dmm lens. " % round(lens0); ru += "Объектив %d мм. " % round(lens0)
    secs = max(1, round(dur))
    en += "Single continuous shot, %d second%s, no cuts." % (secs, "" if secs == 1 else "s")
    ru += "Один непрерывный дубль, %d с, без склеек." % secs
    return {"type": "prompt", "en": en, "ru": ru, "seconds": round(dur, 1), "path_m": round(total, 2)}


SPEED_SHAPES = {
    "even": lambda u: 1.0,
    "slow_mid": lambda u: 1.0 - 0.7 * math.sin(math.pi * u),
    "fast_mid": lambda u: 0.3 + 0.7 * math.sin(math.pi * u),
    "ease_in": lambda u: 0.2 + 0.8 * u,
    "ease_out": lambda u: 1.0 - 0.8 * u,
}


def _pose_at(frames, fr):
    """Поза дубля на дробном кадре: (V, Q, фокусное)."""
    if fr <= frames[0][0]:
        f = frames[0]
        return f[1].copy(), m_to_q(f[2]), f[3]
    if fr >= frames[-1][0]:
        f = frames[-1]
        return f[1].copy(), m_to_q(f[2]), f[3]
    i = int(fr - frames[0][0])
    i = max(0, min(len(frames) - 2, i))
    a, b = frames[i], frames[i + 1]
    k = (fr - a[0]) / max(1e-9, b[0] - a[0])
    return a[1].lerp(b[1], k), m_to_q(a[2]).slerp(m_to_q(b[2]), k), a[3] + (b[3] - a[3]) * k


def _blend(a, b, w):
    return a[0].lerp(b[0], w), a[1].slerp(b[1], w), a[2] + (b[2] - a[2]) * w


# ---------------------------------------------------------------- примесь к Server
class FeaturesMixin:
    def _feat_init(self):
        self.dolly = False
        self.dolly_f0 = 35.0
        self.dolly_d0 = 5.0
        self.orbit = False
        self.orbit_target = ""
        self.orbit_r = 5.0
        self.orbit_az = 0.0
        self.orbit_el = 0.0
        self.ghost_on = False
        self.ghost_name = ""
        self.compare = False
        self.compare_a = ""
        self.compare_b = ""
        self.cmp_frames = None
        self.smooth_orig = {}      # дубль → исходные кадры (для повторного сглаживания)
        self.smooth_amt = {}
        self.render_state = ""
        self.rendering = False
        self.rjob = None
        self.autofocus = False
        self.last_af = 0.0
        self.usb_dev = None
        self.mem_markers = []      # если программа не умеет маркеры — храним сами

    # ---- что умеет программа (телефон по этому списку показывает кнопки)
    def caps(self):
        h = self.h
        c = ["dolly", "orbit", "prompt", "takes_tools", "compare", "render", "notes", "beats"]
        if hasattr(h, "draw_path"):
            c.append("ghost")
        if hasattr(h, "set_dof"):
            c.append("dof")
        if hasattr(h, "ray_distance"):
            c.append("focus_at")
        return c

    # ---- дубли как данные
    def _frames(self, name):
        try:
            fr = self.h.take_frames(name) if hasattr(self.h, "take_frames") else None
        except Exception as e:
            self.h.log("take_frames:", e)
            fr = None
        return fr or []

    def _new_take_name(self):
        nums = [int(n[-2:]) for n in self.h.takes() if n[-2:].isdigit()]
        self.take = max([0] + nums) + 1
        return "CamMoves_Take_%02d" % self.take

    def _write_poses(self, poses, fr0, name=None, replace=False):
        if not poses:
            return ""
        name = name or self._new_take_name()
        frames = [(fr0 + i, p, q.to_m(), lens) for i, (p, q, lens) in enumerate(poses)]
        if replace and name in self.h.takes():
            self.h.delete_take(name)
        self.h.write_take(name, frames)
        return name

    def take_smooth(self, name, amount, what="all"):
        name = name or self.h.active_take() or (self.h.takes()[-1] if self.h.takes() else "")
        if not name:
            return
        if name not in self.smooth_orig:
            self.smooth_orig[name] = self._frames(name)
        orig = self.smooth_orig[name]
        if len(orig) < 3:
            return
        amount = max(0.0, min(1.0, float(amount)))
        sigma = amount * 0.5 * self._fps()
        pos = [f[1] for f in orig]
        qs = [m_to_q(f[2]) for f in orig]
        for i in range(1, len(qs)):                 # одна полусфера, иначе сглаживание «перевернёт» камеру
            if qs[i].dot(qs[i - 1]) < 0:
                qs[i] = Q(-qs[i].w, -qs[i].x, -qs[i].y, -qs[i].z)
        if what in ("all", "pos"):
            xs, ys, zs = _gauss([p.x for p in pos], sigma), _gauss([p.y for p in pos], sigma), _gauss([p.z for p in pos], sigma)
            pos = [V(xs[i], ys[i], zs[i]) for i in range(len(pos))]
        if what in ("all", "rot"):
            cw = _gauss([q.w for q in qs], sigma); cx = _gauss([q.x for q in qs], sigma)
            cy = _gauss([q.y for q in qs], sigma); cz = _gauss([q.z for q in qs], sigma)
            qs = [Q(cw[i], cx[i], cy[i], cz[i]).normalized() for i in range(len(qs))]
        was_active = self.h.active_take() == name
        frames = [(orig[i][0], pos[i], qs[i].to_m(), orig[i][3]) for i in range(len(orig))]
        self.h.delete_take(name)
        self.h.write_take(name, frames)
        self.smooth_amt[name] = amount
        if was_active:
            self.h.select_take(name)
        if self.ghost_on and self.ghost_name == name:
            self._ghost_build(name)

    def take_speed(self, name, factor, shape):
        name = name or self.h.active_take() or (self.h.takes()[-1] if self.h.takes() else "")
        src = self._frames(name)
        if len(src) < 2:
            return ""
        f0, f1 = src[0][0], src[-1][0]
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
            x = i / n_out * steps
            j = min(steps - 1, int(x))
            c = (cum[j] + (cum[j + 1] - cum[j]) * (x - j)) / tot
            poses.append(_pose_at(src, f0 + c * n_src))
        return self._write_poses(poses, f0)

    def take_comp(self, parts, blend):
        start, end_sc = self._start(), self._end()
        data = {}
        for p_ in parts:
            nm = str(p_.get("name", ""))
            if nm in self.h.takes() and nm not in data:
                data[nm] = self._frames(nm)
        parts = sorted([(str(p_.get("name", "")), int(p_.get("from", start))) for p_ in parts
                        if data.get(str(p_.get("name", "")))], key=lambda x: x[1])
        if not parts:
            return ""
        parts[0] = (parts[0][0], start)
        last = data[parts[-1][0]]
        end = min(end_sc, max(last[-1][0], parts[-1][1] + 1))
        half = max(1, int(blend)) / 2.0
        poses = []
        for fr in range(start, end + 1):
            ks = [i for i, (_, f0) in enumerate(parts) if f0 <= fr]
            k = max(ks) if ks else 0
            pose = _pose_at(data[parts[k][0]], fr)
            if k + 1 < len(parts) and fr > parts[k + 1][1] - half:
                w = (fr - (parts[k + 1][1] - half)) / (2 * half)
                w = w * w * (3 - 2 * w)
                pose = _blend(pose, _pose_at(data[parts[k + 1][0]], fr), w)
            if k > 0 and fr < parts[k][1] + half:
                w = (fr - (parts[k][1] - half)) / (2 * half)
                w = w * w * (3 - 2 * w)
                pose = _blend(_pose_at(data[parts[k - 1][0]], fr), pose, w)
            poses.append(pose)
        return self._write_poses(poses, start)

    # ---- призрак: линия пути дубля
    def _ghost_build(self, name):
        fr = self._frames(name)
        if len(fr) >= 2 and hasattr(self.h, "draw_path"):
            self.h.draw_path([f[1] for f in fr])
            self.ghost_name = name

    def ghost_set(self, on, name=None):
        self.ghost_on = bool(on)
        if not on:
            if hasattr(self.h, "clear_path"):
                self.h.clear_path()
            return
        tk = self.h.takes()
        name = name or self.h.active_take() or (tk[-1] if tk else "")
        if name:
            self._ghost_build(name)

    # ---- сравнение двух дублей рядом
    def compare_set(self, on, a="", b=""):
        self.compare = False
        self.compare_a = self.compare_b = ""
        self.cmp_frames = None
        if not on or b not in self.h.takes() or not hasattr(self.h, "grab_pose_jpeg"):
            return
        if a and a in self.h.takes():
            self.h.select_take(a)
        self.cmp_frames = self._frames(b)
        if not self.cmp_frames:
            return
        self.compare, self.compare_a, self.compare_b = True, a, b
        self.set_frame(self._start())

    def _grab_compare(self):
        w2 = max(160, self.stream_width // 2)
        h = self.h
        a = h.grab_jpeg_sync(w2) if hasattr(h, "grab_jpeg_sync") else h.grab_jpeg(w2)
        p, q, lens = _pose_at(self.cmp_frames, self.frame())
        b = self.h.grab_pose_jpeg(p, q.to_m(), lens, w2)
        return a, b

    def send_image_b(self, jpeg):
        size = 60000 if self.tcp is not None else 1100
        cnt = (len(jpeg) + size - 1) // size
        if cnt > 400:
            return
        fid = self.frame_id & 0xFFFFFFFF
        for i in range(cnt):
            self._out(IMG_MAGIC_B + struct.pack(">IHH", fid, i, cnt) + jpeg[i * size:(i + 1) * size])

    # ---- маркеры: заметки и ритм
    def markers(self):
        if hasattr(self.h, "markers"):
            try:
                return self.h.markers()
            except Exception:
                pass
        return sorted(self.mem_markers)

    def add_marker(self, frame, text):
        if hasattr(self.h, "add_marker"):
            try:
                self.h.add_marker(int(frame), text)
                return
            except Exception as e:
                self.h.log("marker:", e)
        self.mem_markers.append([int(frame), text])

    def remove_markers(self, prefix):
        if hasattr(self.h, "remove_markers"):
            try:
                self.h.remove_markers(prefix)
            except Exception:
                pass
        self.mem_markers = [m for m in self.mem_markers if not m[1].startswith(prefix)]

    # ---- dolly zoom и облёт
    def _orbit_point(self):
        h = self.h
        if self.orbit_target and hasattr(h, "object_center"):
            try:
                return h.object_center(self.orbit_target)
            except Exception:
                return None
        return h.cursor_point() if hasattr(h, "cursor_point") else V()

    def orbit_start(self, name):
        self.orbit_target = name or ""
        T = self._orbit_point()
        if T is None:
            self.orbit = False
            return
        p, _ = self.h.camera_world()
        d = p - T
        r = max(0.3, d.length())
        self.orbit_r = r
        self.orbit_az = math.atan2(d.y, d.x)
        self.orbit_el = math.asin(max(-1.0, min(1.0, d.z / r)))
        if self.dolly:
            self.dolly_f0 = self.h.lens()
        self.orbit = True
        self.recenter = True

    def dolly_set(self, on):
        if on:
            self.dolly_f0 = self.h.lens()
            T = self._orbit_point() if self.orbit else None
            if T is None and hasattr(self.h, "ray_distance"):
                d = self.h.ray_distance(0.5, 0.5)
                self.dolly_d0 = d if d else 5.0
            elif T is not None:
                self.dolly_d0 = (self.h.camera_world()[0] - T).length()
            else:
                self.dolly_d0 = 5.0
        self.dolly = bool(on)

    def feat_pose(self, loc, rot_q, lens, roll):
        """Поправка позы для облёта и dolly zoom. rot_q — Q, lens — фокусное с телефона."""
        if self.orbit:
            T = self._orbit_point()
            if T is not None:
                r = self.orbit_r
                if self.dolly and lens:
                    r = r * (lens / max(self.dolly_f0, 1.0))
                az, el = self.orbit_az, self.orbit_el
                dpos = loc - (self.base_loc + self.joy_pos) if self.base_loc is not None else V()
                loc = T + V(r * math.cos(el) * math.cos(az), r * math.cos(el) * math.sin(az), r * math.sin(el)) + dpos
                look = T - loc
                if look.length() > 1e-4:
                    m = _look_m(look)
                    if not self.lock_roll and abs(roll) > 1e-4:
                        c, s = math.cos(-roll), math.sin(-roll)
                        rz = [[c, -s, 0], [s, c, 0], [0, 0, 1]]
                        m = [[sum(m[i][k] * rz[k][j] for k in range(3)) for j in range(3)] for i in range(3)]
                    rot_q = m_to_q(m)
                return loc, rot_q
        if self.dolly and lens:
            fwd = m_vec(rot_q.to_m(), V(0, 0, -1))
            want = self.dolly_d0 * (lens / max(self.dolly_f0, 1.0))
            loc = loc + fwd * (self.dolly_d0 - want)
        return loc, rot_q

    def feat_joy(self, j, dt):
        """True — джойстики заняты облётом."""
        if not self.orbit:
            return False
        rs = math.radians(self.joy_rot_speed)
        self.orbit_az -= (float(j.get("truck", 0.0)) + float(j.get("pan", 0.0))) * rs * dt
        self.orbit_el += (float(j.get("tilt", 0.0)) + float(j.get("boom", 0.0)) * 0.5) * rs * dt
        self.orbit_el = max(math.radians(-85), min(math.radians(85), self.orbit_el))
        self.orbit_r = max(0.3, self.orbit_r - float(j.get("dolly", 0.0)) * self.joy_move_speed * dt)
        return True

    # ---- глубина резкости
    def dof_cmd(self, msg):
        h = self.h
        if not hasattr(h, "set_dof"):
            return
        on, fs, dist = h.dof_state() if hasattr(h, "dof_state") else (False, 2.8, 10.0)
        if "on" in msg:
            on = bool(msg["on"])
        if "fstop" in msg:
            fs = max(0.5, float(msg["fstop"]))
        if "dist" in msg:
            dist = max(0.05, float(msg["dist"]))
            self.autofocus = False
        if "auto" in msg:
            self.autofocus = bool(msg["auto"])
        h.set_dof(on, fs, dist)

    def focus_at(self, x, y):
        h = self.h
        if not (hasattr(h, "ray_distance") and hasattr(h, "set_dof")):
            return
        d = h.ray_distance(float(x), float(y))
        if d:
            _, fs, _ = h.dof_state() if hasattr(h, "dof_state") else (True, 2.8, d)
            h.set_dof(True, fs, d)
            self.autofocus = False

    def _autofocus_tick(self, now):
        if not self.autofocus or now - self.last_af < 0.1 or not hasattr(self.h, "ray_distance"):
            return
        self.last_af = now
        on, fs, cur = self.h.dof_state() if hasattr(self.h, "dof_state") else (False, 2.8, 10.0)
        if not on:
            return
        d = self.h.ray_distance(0.5, 0.5)
        if d:
            self.h.set_dof(True, fs, cur + (d - cur) * 0.35)

    # ---- рендер на телефон: кадр, видео сцены, превиз для ИИ
    def render_start(self, kind, scale=100):
        if self.rendering:
            return
        h = self.h
        if kind == "previz":
            ar = h.aspect()
            width = 1280 if ar >= 1 else 720
            tk = h.takes()
            if not h.active_take() and tk:
                h.select_take(tk[-1])
            fr = self._frames(h.active_take()) if h.active_take() else []
            a, b = (fr[0][0], fr[-1][0]) if fr else (self._start(), self._end())
        else:
            base = 1920 if h.aspect() >= 1 else 1080
            width = max(320, int(base * max(25, min(100, int(scale))) / 100))
            a, b = self._start(), self._end()
            if kind in ("scene", "anim"):
                # видео сцены снимаем камерой последнего дубля (после предыдущего рендера активна живая камера, она стоит на месте)
                tk = h.takes()
                if not h.active_take() and tk:
                    h.select_take(tk[-1])
                fr = self._frames(h.active_take()) if h.active_take() else []
                self._dbg("scene take", h.active_take(), "frames", len(fr), (fr[0][0], fr[-1][0], fr[0][1], fr[-1][1]) if fr else None)
                if fr:
                    a, b = fr[0][0], fr[-1][0]
        self._rj_poses = None
        try:
            if kind in ("previz", "scene", "anim") and fr and hasattr(h, "render_pose_jpeg"):
                self._rj_poses = {int(x[0]): (x[1], x[2], x[3]) for x in fr}
        except Exception:
            self._rj_poses = None
        if kind == "still":
            a = b = self.frame()
        self.rjob = {"kind": kind, "width": width, "f": a, "end": b, "jpgs": [], "t0": time.time(),
                     "frame0": self.frame()}
        self.rendering = True
        self.render_state = "rendering"
        self.play(False)
        if hasattr(h, "previz_begin"):
            try:
                h.previz_begin(kind == "previz")
            except Exception:
                pass

    def _dbg(self, *a):
        # журнал только для разработки: включается переменной окружения CAMMOVES_DEBUG=1
        if not os.environ.get("CAMMOVES_DEBUG"):
            return
        try:
            import tempfile
            with open(os.path.join(tempfile.gettempdir(), "cammoves_debug.log"), "a") as lf:
                lf.write("%s %s\n" % (time.strftime("%H:%M:%S"), " ".join(str(x) for x in a)))
        except Exception:
            pass

    def _render_step(self):
        try:
            self._render_step_inner()
        except Exception as e:
            import traceback
            self._dbg("render_step error:", traceback.format_exc())
            try:
                self.rjob = None
                self.rendering = False
                self.render_state = "error: %s" % e
            except Exception:
                pass

    def _render_step_inner(self):
        j = self.rjob
        h = self.h
        if j["kind"] != "still":
            self.set_frame(j["f"])
        if hasattr(h, "refresh"):
            h.refresh()
        pz = getattr(self, "_rj_poses", None)
        if pz and int(j["f"]) in pz and hasattr(h, "render_pose_jpeg"):
            pp = pz[int(j["f"])]
            img = h.render_pose_jpeg(pp[0], pp[1], pp[2], j["width"])
        else:
            img = h.render_jpeg(j["width"]) if hasattr(h, "render_jpeg") else h.grab_jpeg(j["width"])
        if img:
            j["jpgs"].append(img)
        j["f"] += 1
        if j["f"] > j["end"]:
            self._render_finish()

    def _render_finish(self):
        j, self.rjob = self.rjob, None
        h = self.h
        if hasattr(h, "previz_end"):
            try:
                h.previz_end()
            except Exception:
                pass
        try:
            self.set_frame(j["frame0"])
        except Exception:
            pass
        # после любого рендера возвращаемся к живой камере (она снова ведётся с телефона):
        # иначе вид остаётся на камере дубля и картинка «замирает», хотя телефон двигает живую камеру
        try:
            if h.active_take():
                h.select_take("")
        except Exception:
            pass
        self.rendering = False
        stamp = time.strftime("%Y%m%d_%H%M%S")
        secs = round(time.time() - j["t0"], 1)
        if not j["jpgs"]:
            self.render_state = "error: no frames"
            return
        if j["kind"] == "still":
            data = j["jpgs"][0]
            meta = {"type": "file", "kind": "image", "name": "CamMoves3D_%s.jpg" % stamp, "size": len(data),
                    "seconds": secs}
        else:
            data = b"".join(struct.pack(">I", len(x)) + x for x in j["jpgs"])
            pre = "previz" if j["kind"] == "previz" else "scene"
            meta = {"type": "file", "kind": "frames", "fps": self._fps(), "count": len(j["jpgs"]),
                    "name": "CamMoves3D_%s_%s.mp4" % (pre, stamp), "size": len(data), "seconds": secs}
        threading.Thread(target=self._send_file, args=(data, meta), daemon=True).start()

    def _offer_file(self, hdr, data):
        """Если компьютер не может сам открыть соединение с телефоном (macOS запретил программе локальную сеть),
        открываем порт у себя и зовём телефон: он заберёт файл сам. Ждём до 25 с."""
        srv = None
        try:
            srv = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
            srv.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
            srv.bind(("0.0.0.0", FILE_PORT + 1))
            srv.listen(1)
            srv.settimeout(2.0)
            t_end = time.time() + 25.0
            while time.time() < t_end and self.running:
                self.out_json({"type": "file_ready", "port": FILE_PORT + 1})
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
            self.h.log("file pull:", e)
        finally:
            if srv is not None:
                try:
                    srv.close()
                except Exception:
                    pass
        return False

    def _send_file(self, data, meta):
        """Готовый рендер → телефон. Если соединение не прошло (macOS запретил программе локальную сеть,
        телефон на миг ушёл из Wi-Fi), повторяем до 2 минут: включил доступ — файл дошёл, рендер не теряется."""
        import errno
        self.render_state = "sending"
        self._dbg("send start", meta.get("name"), len(data))
        hdr = json.dumps(meta, ensure_ascii=False).encode("utf-8")
        if self.box is not None:
            hdr, data = self.box.seal(hdr), self.box.seal(data)
        t_end = time.time() + 120.0
        while True:
            try:
                # порядок: 1) кабель, 2) любой телефон по USB, 3) Wi-Fi по адресу, с которого пришли пакеты
                s = None
                errs = []
                if self.usb_dev is not None:
                    try:
                        s = usbmux.connect(self.usb_dev, FILE_PORT)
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
                if s is None and self.addr:
                    try:
                        s = socket.create_connection((self.addr[0], FILE_PORT), timeout=5)
                    except Exception as e4:
                        errs.append(e4)
                if s is None and self._offer_file(hdr, data):
                    self.render_state = "done"
                    return
                if s is None:
                    raise (errs[-1] if errs else ConnectionError("no phone address"))
                s.settimeout(60)
                usbmux.send_framed(s, hdr)
                usbmux.send_framed(s, data)
                s.close()
                self.render_state = "done"
                return
            except Exception as e:
                self.h.log("file:", e)
                self._dbg("send error", repr(e))
                blocked = isinstance(e, OSError) and e.errno in (errno.EHOSTUNREACH, errno.EPERM, errno.EACCES) \
                    and sys.platform == "darwin"
                if blocked:
                    self.render_state = ("error: Mac blocks this app from the local network. Open System Settings > "
                                         "Privacy & Security > Local Network and turn it on — the video will arrive by itself.")
                else:
                    self.render_state = "error: %s" % e
                if time.time() > t_end or not self.running:
                    return
                time.sleep(3.0)

    # ---- команды
    def feat_cmd(self, c, msg):
        """True — команда обработана здесь."""
        h = self.h
        if c == "take_smooth":
            self.take_smooth(msg.get("name"), msg.get("amount", 0.0), msg.get("what", "all"))
        elif c == "take_speed":
            nm = self.take_speed(msg.get("name"), msg.get("factor", 1.0), msg.get("shape", "even"))
            if nm:
                self.toast = nm
        elif c == "take_comp":
            nm = self.take_comp(msg.get("parts", []), msg.get("blend", 12))
            if nm:
                self.toast = nm
        elif c == "ghost":
            self.ghost_set(msg.get("on", True), msg.get("name"))
        elif c == "compare":
            self.compare_set(msg.get("on", False), msg.get("a", ""), msg.get("b", ""))
        elif c == "describe":
            tk = h.takes()
            nm = msg.get("name") or h.active_take() or (tk[-1] if tk else "")
            res = describe(self._frames(nm), self._fps()) if nm else None
            if res:
                res["take"] = nm
            self.out_json(res or {"type": "prompt", "take": "", "en": "", "ru": ""})
        elif c == "note":
            text = str(msg.get("text", "")).strip()[:60]
            if text:
                self.add_marker(msg.get("frame", self.frame()), "🎙 " + text)
        elif c == "beat_markers":
            self.remove_markers("♪")
            for i, fr in enumerate(msg.get("frames", [])[:400]):
                self.add_marker(int(fr), "♪" if i % 4 else "♪1")
        elif c == "dolly":
            self.dolly_set(bool(msg.get("on")))
        elif c == "orbit":
            if msg.get("on"):
                self.orbit_start(msg.get("target", ""))
            else:
                self.orbit = False
                self.recenter = True
        elif c == "render":
            self.render_start(msg.get("kind", "still"), int(msg.get("scale", 100)))
        elif c == "dof":
            self.dof_cmd(msg)
        elif c == "focus_at":
            self.focus_at(msg.get("x", 0.5), msg.get("y", 0.5))
        else:
            return False
        return True

    def feat_status(self, st):
        h = self.h
        on, fs, dist = h.dof_state() if hasattr(h, "dof_state") else (False, 2.8, 10.0)
        act = h.active_take()
        st.update({
            "caps": self.caps(), "markers": self.markers(),
            "dolly": self.dolly, "orbit": self.orbit, "orbit_target": self.orbit_target,
            "objects": (h.objects() if hasattr(h, "objects") else [])[:60],
            "ghost": self.ghost_on, "compare": self.compare, "compare_a": self.compare_a, "compare_b": self.compare_b,
            "take_smooth": self.smooth_amt.get(act, 0.0),
            "render_state": self.render_state, "rendering": self.rendering,
            "dof": on, "fstop": fs, "focus_dist": dist, "autofocus": self.autofocus,
        })
        return st
