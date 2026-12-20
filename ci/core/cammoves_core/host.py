"""Интерфейс адаптера программы. Все позы — в нейтральной системе ядра (mathx)."""


class HostAdapter:
    name = "Host"                 # показывается на телефоне
    native_timeline = True        # False — ядро ведёт свою шкалу времени (Unreal)

    # --- камера
    def camera_world(self):                 # -> (V позиция в метрах, матрица 3×3)
        raise NotImplementedError
    def set_camera_world(self, pos, m, lens=None):
        raise NotImplementedError
    def lens(self): return 35.0
    def camera_name(self): return ""
    def cameras(self): return []
    def select_camera(self, name): pass
    def new_camera(self): pass

    # --- время (если native_timeline)
    def frame(self): return 0
    def start(self): return 0
    def end(self): return 240
    def fps(self): return 24.0
    def playing(self): return False
    def play(self, on): pass
    def set_frame(self, f): pass

    # --- дубли
    def write_take(self, name, frames):     # frames: [(кадр, V, матрица, фокусное)]
        raise NotImplementedError
    def takes(self): return []
    def select_take(self, name): pass       # "" — живая камера
    def delete_take(self, name): pass
    def rename_take(self, name, new): pass
    def active_take(self): return ""

    # --- картинка
    def grab_jpeg(self, width): return None  # bytes (JPEG или PNG) — снимок через живую камеру
    def aspect(self): return 16 / 9
    def set_aspect(self, w, h): pass

    # --- служебное
    def log(self, *a): print("CamMoves3D:", *a)
