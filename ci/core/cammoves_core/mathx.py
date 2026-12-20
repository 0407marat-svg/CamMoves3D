"""Мини-математика без зависимостей: векторы, кватернионы, матрицы 3×3.
Общая система координат ядра («нейтральная»): Z вверх, правая, метры.
Камера: смотрит вдоль своей −Z, верх — +Y (как в Blender)."""
import math


class V:
    __slots__ = ("x", "y", "z")

    def __init__(self, x=0.0, y=0.0, z=0.0):
        self.x, self.y, self.z = float(x), float(y), float(z)

    def __add__(s, o): return V(s.x + o.x, s.y + o.y, s.z + o.z)
    def __sub__(s, o): return V(s.x - o.x, s.y - o.y, s.z - o.z)
    def __mul__(s, k): return V(s.x * k, s.y * k, s.z * k)
    __rmul__ = __mul__
    def dot(s, o): return s.x * o.x + s.y * o.y + s.z * o.z
    def length(s): return math.sqrt(s.dot(s))
    def lerp(s, o, t): return s + (o - s) * t
    def copy(s): return V(s.x, s.y, s.z)
    def tup(s): return (s.x, s.y, s.z)
    def __repr__(s): return "V(%.3f, %.3f, %.3f)" % (s.x, s.y, s.z)


def m_mul(a, b):
    return [[sum(a[i][k] * b[k][j] for k in range(3)) for j in range(3)] for i in range(3)]


def m_vec(m, v):
    return V(m[0][0] * v.x + m[0][1] * v.y + m[0][2] * v.z,
             m[1][0] * v.x + m[1][1] * v.y + m[1][2] * v.z,
             m[2][0] * v.x + m[2][1] * v.y + m[2][2] * v.z)


def m_T(m):
    return [[m[j][i] for j in range(3)] for i in range(3)]


def rot_x(a):
    c, s = math.cos(a), math.sin(a)
    return [[1, 0, 0], [0, c, -s], [0, s, c]]


def rot_y(a):
    c, s = math.cos(a), math.sin(a)
    return [[c, 0, s], [0, 1, 0], [-s, 0, c]]


def rot_z(a):
    c, s = math.cos(a), math.sin(a)
    return [[c, -s, 0], [s, c, 0], [0, 0, 1]]


def euler_xyz_to_m(x, y, z):
    """Порядок Blender 'XYZ': R = Rz · Ry · Rx."""
    return m_mul(rot_z(z), m_mul(rot_y(y), rot_x(x)))


def m_to_euler_xyz(m):
    sy = -m[2][0]
    sy = max(-1.0, min(1.0, sy))
    y = math.asin(sy)
    if abs(sy) < 0.9999:
        x = math.atan2(m[2][1], m[2][2])
        z = math.atan2(m[1][0], m[0][0])
    else:
        x = math.atan2(-m[1][2], m[1][1])
        z = 0.0
    return x, y, z


class Q:
    __slots__ = ("w", "x", "y", "z")

    def __init__(self, w=1.0, x=0.0, y=0.0, z=0.0):
        self.w, self.x, self.y, self.z = float(w), float(x), float(y), float(z)

    def normalized(s):
        n = math.sqrt(s.w * s.w + s.x * s.x + s.y * s.y + s.z * s.z) or 1.0
        return Q(s.w / n, s.x / n, s.y / n, s.z / n)

    def dot(s, o): return s.w * o.w + s.x * o.x + s.y * o.y + s.z * o.z

    def slerp(s, o, t):
        d = s.dot(o)
        if d < 0:
            o = Q(-o.w, -o.x, -o.y, -o.z)
            d = -d
        if d > 0.9995:
            return Q(s.w + (o.w - s.w) * t, s.x + (o.x - s.x) * t,
                     s.y + (o.y - s.y) * t, s.z + (o.z - s.z) * t).normalized()
        th = math.acos(d)
        a = math.sin((1 - t) * th) / math.sin(th)
        b = math.sin(t * th) / math.sin(th)
        return Q(s.w * a + o.w * b, s.x * a + o.x * b, s.y * a + o.y * b, s.z * a + o.z * b)

    def to_m(s):
        w, x, y, z = s.w, s.x, s.y, s.z
        return [[1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
                [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
                [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]]

    def tup(s): return (s.w, s.x, s.y, s.z)


def m_to_q(m):
    t = m[0][0] + m[1][1] + m[2][2]
    if t > 0:
        s = math.sqrt(t + 1.0) * 2
        return Q(0.25 * s, (m[2][1] - m[1][2]) / s, (m[0][2] - m[2][0]) / s, (m[1][0] - m[0][1]) / s).normalized()
    if m[0][0] > m[1][1] and m[0][0] > m[2][2]:
        s = math.sqrt(1.0 + m[0][0] - m[1][1] - m[2][2]) * 2
        return Q((m[2][1] - m[1][2]) / s, 0.25 * s, (m[0][1] + m[1][0]) / s, (m[0][2] + m[2][0]) / s).normalized()
    if m[1][1] > m[2][2]:
        s = math.sqrt(1.0 + m[1][1] - m[0][0] - m[2][2]) * 2
        return Q((m[0][2] - m[2][0]) / s, (m[0][1] + m[1][0]) / s, 0.25 * s, (m[1][2] + m[2][1]) / s).normalized()
    s = math.sqrt(1.0 + m[2][2] - m[0][0] - m[1][1]) * 2
    return Q((m[1][0] - m[0][1]) / s, (m[0][2] + m[2][0]) / s, (m[1][2] + m[2][1]) / s, 0.25 * s).normalized()


def heading(m):
    """Курс камеры по горизонту (как в Blender-аддоне)."""
    f = m_vec(m, V(0, 0, -1))
    if math.hypot(f.x, f.y) < 0.2:
        f = m_vec(m, V(0, 1, 0))
    return math.atan2(f.y, f.x)


def wrap(a):
    return (a + math.pi) % (2 * math.pi) - math.pi


# ---------------------------------------------------------------- переходы к программам
# Каждая функция переводит нейтральную позу (позиция в метрах, матрица поворота камеры)
# в систему координат программы и обратно.

def _cols(m):
    return [V(m[0][j], m[1][j], m[2][j]) for j in range(3)]


def to_yup_rh(pos, m, unit=1.0):
    """Maya: Y вверх, правая; камера смотрит −Z (как и у нас). unit — метров → единиц сцены."""
    C = [[1, 0, 0], [0, 0, 1], [0, -1, 0]]      # поворот на −90° вокруг X
    return m_vec(C, pos) * unit, m_mul(C, m)


def from_yup_rh(pos, m, unit=1.0):
    C = [[1, 0, 0], [0, 0, -1], [0, 1, 0]]
    return m_vec(C, pos) * (1.0 / unit), m_mul(C, m)


_SWAP = [[1, 0, 0], [0, 0, 1], [0, 1, 0]]          # Y↔Z: правая Z-вверх ↔ левая Y-вверх
_FLIPZ = [[1, 0, 0], [0, 1, 0], [0, 0, -1]]         # камера −Z ↔ +Z


def to_yup_lh(pos, m, unit=1.0):
    """Cinema 4D и Unity: Y вверх, левая; камера смотрит +Z."""
    return m_vec(_SWAP, pos) * unit, m_mul(_SWAP, m_mul(m, _FLIPZ))


def from_yup_lh(pos, m, unit=1.0):
    return m_vec(_SWAP, pos) * (1.0 / unit), m_mul(_SWAP, m_mul(m, _FLIPZ))


_UE_P = [[1, 0, 0], [0, -1, 0], [0, 0, 1]]
_UE_Q = [[0, 1, 0], [0, 0, 1], [-1, 0, 0]]          # оси камеры UE (вперёд X, вправо Y, вверх Z) → оси камеры ядра
_UE_QI = m_T(_UE_Q)


def to_unreal(pos, m):
    """Unreal: Z вверх, левая, сантиметры; камера смотрит +X, вправо +Y, вверх +Z."""
    return m_vec(_UE_P, pos) * 100.0, m_mul(_UE_P, m_mul(m, _UE_Q))


def from_unreal(pos, m):
    return m_vec(_UE_P, pos) * 0.01, m_mul(_UE_P, m_mul(m, _UE_QI))


def m_columns(m):
    return _cols(m)
