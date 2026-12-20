"""Запускается внутри Blender на Windows: дополнение включается, сервер и маячок mDNS поднимаются."""
import sys, time, socket, struct
import bpy
import addon_utils

mod_name = "bl_ext.user_default.phonecam"
ok = True
def check(name, cond, info=""):
    global ok
    print(("PASS " if cond else "FAIL ") + name + ((" — " + str(info)) if info else ""))
    ok = ok and bool(cond)

try:
    bpy.ops.preferences.addon_enable(module=mod_name)
except Exception as e:
    print("enable:", e)
m = sys.modules.get(mod_name)
check("add-on imported on " + sys.platform, m is not None)
if m is not None:
    check("panel class registered", hasattr(bpy.types, "PHONECAM_OT_start") or hasattr(m, "PHONECAM_OT_stop"))
    try:
        m._bonjour_start(9579)
        time.sleep(1.0)
        b = m._st.get("bonjour")
        check("mdns beacon started", isinstance(b, tuple) and b[0] == "mdns", repr(b)[:60])
        q = struct.pack(">HHHHHH", 1, 0, 1, 0, 0, 0) + m.mdns._name("_phonecam._udp.local") + struct.pack(">HH", 12, 1)
        got = None
        for dest in ("224.0.0.251", m.local_ip(), "127.0.0.1"):
            s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM); s.settimeout(2.0)
            try:
                s.sendto(q, (dest, 5353)); got, _ = s.recvfrom(9000); print("answered via", dest); break
            except Exception:
                got = None
            finally:
                s.close()
        check("mdns answers", bool(got) and struct.pack(">H", 9579) in got)
        m._bonjour_stop()
    except Exception as e:
        import traceback; traceback.print_exc()
        check("bonjour", False, repr(e))
    try:
        box = m.crypto.Box("4821")
        check("crypto on windows", m.crypto.Box("4821").open(box.seal(b"hello" * 30)) == b"hello" * 30)
    except Exception as e:
        check("crypto", False, repr(e))
print("ALL OK" if ok else "FAILED")
sys.exit(0 if ok else 1)
