"""CamMoves3D core — общий для плагинов Maya, Cinema 4D и Unreal.
Сеть (Wi-Fi + кабель), PIN-шифрование, поза телефона → камера, джойстики, запись дублей,
картинка на телефон. Программу подключает «адаптер» (см. host.py)."""
from .server import Server, VERSION  # noqa: F401
from .host import HostAdapter  # noqa: F401
