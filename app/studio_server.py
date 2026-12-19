"""
Spec2Signoff — Tang Primer 25K Live AI Accelerator Studio Server
================================================================
Zero external pip dependencies! Uses pure Python stdlib + native Windows
Win32 ctypes COM port driver (115,200 baud 8N1 over onboard BL616 USB-C UART
on pins C3/B3) with automatic bit-exact RTL simulator fallback when unplugged.
"""
import ctypes
import ctypes.wintypes as wt
import http.server
import json
import os
import shutil
import socketserver
import struct
import subprocess
import sys
import threading
import time
import webbrowser

APP_DIR = os.path.dirname(os.path.abspath(__file__))
WEIGHTS = json.load(open(os.path.join(APP_DIR, "fc10_weights.json"), "r"))
FC_SHIFT = int(WEIGHTS["shift"])
LABELS = WEIGHTS.get("labels", list("0123456789ABCDEFGHIJKLMNOPQRSTUVWXYZ"))
NUM_CLASSES = len(LABELS)
W36 = WEIGHTS["W36"]  # 64 x 36
B36 = WEIGHTS["B36"]  # 36

W_CONV = [
    [[0, 0, 0], [0, 2, 0], [0, 0, 0]],
    [[-1, 0, 1], [-2, 0, 2], [-1, 0, 1]],
    [[-1, -2, -1], [0, 0, 0], [1, 2, 1]],
    [[-1, -1, -1], [-1, 8, -1], [-1, -1, -1]],
]

# ---------------------------------------------------------------------------
# Zero-Dependency Native Windows COM Port Driver (Win32 kernel32 via ctypes)
# ---------------------------------------------------------------------------
class DCB(ctypes.Structure):
    _fields_ = [
        ("DCBlength", wt.DWORD), ("BaudRate", wt.DWORD), ("fBits", wt.DWORD),
        ("wReserved", wt.WORD), ("XonLim", wt.WORD), ("XoffLim", wt.WORD),
        ("ByteSize", wt.BYTE), ("Parity", wt.BYTE), ("StopBits", wt.BYTE),
        ("XonChar", ctypes.c_char), ("XoffChar", ctypes.c_char),
        ("ErrorChar", ctypes.c_char), ("EofChar", ctypes.c_char),
        ("EvtChar", ctypes.c_char), ("wReserved1", wt.WORD),
    ]

class COMMTIMEOUTS(ctypes.Structure):
    _fields_ = [
        ("ReadIntervalTimeout", wt.DWORD),
        ("ReadTotalTimeoutMultiplier", wt.DWORD),
        ("ReadTotalTimeoutConstant", wt.DWORD),
        ("WriteTotalTimeoutMultiplier", wt.DWORD),
        ("WriteTotalTimeoutConstant", wt.DWORD),
    ]

def list_com_ports():
    ports = []
    if os.name == "nt":
        try:
            import winreg
            key = winreg.OpenKey(winreg.HKEY_LOCAL_MACHINE, r"HARDWARE\DEVICEMAP\SERIALCOMM")
            i = 0
            while True:
                try:
                    name, val, _ = winreg.EnumValue(key, i)
                    ports.append({"port": val, "desc": name})
                    i += 1
                except OSError:
                    break
            winreg.CloseKey(key)
        except Exception:
            pass
    return sorted(ports, key=lambda x: x["port"])

class WinSerial:
    def __init__(self, port, baud=115200, timeout_ms=1200):
        self.k32 = ctypes.windll.kernel32
        self.k32.CreateFileW.restype = wt.HANDLE
        dev = f"\\\\.\\{port}"
        h = self.k32.CreateFileW(dev, 0xC0000000, 0, None, 3, 0, None)
        if h == wt.HANDLE(-1).value or h == 0:
            raise OSError(f"Cannot open {port} (in use or unavailable)")
        self.h = h
        dcb = DCB()
        dcb.DCBlength = ctypes.sizeof(DCB)
        self.k32.GetCommState(h, ctypes.byref(dcb))
        dcb.BaudRate = baud
        dcb.ByteSize = 8
        dcb.Parity = 0
        dcb.StopBits = 0
        dcb.fBits = 0x0001  # fBinary = 1, no flow control
        self.k32.SetCommState(h, ctypes.byref(dcb))
        to = COMMTIMEOUTS(50, 0, timeout_ms, 0, timeout_ms)
        self.k32.SetCommTimeouts(h, ctypes.byref(to))
        self.k32.PurgeComm(h, 0x000F)

    def purge(self):
        self.k32.PurgeComm(self.h, 0x000F)

    def write(self, data: bytes):
        n = wt.DWORD(0)
        ok = self.k32.WriteFile(self.h, data, len(data), ctypes.byref(n), None)
        if not ok or n.value != len(data):
            raise OSError("UART write failed")
        return n.value

    def read_exact(self, length: int) -> bytes:
        buf = bytearray()
        deadline = time.time() + 2.5
        while len(buf) < length and time.time() < deadline:
            rem = length - len(buf)
            chunk = ctypes.create_string_buffer(rem)
            n = wt.DWORD(0)
            self.k32.ReadFile(self.h, chunk, rem, ctypes.byref(n), None)
            if n.value > 0:
                buf.extend(chunk.raw[:n.value])
            else:
                time.sleep(0.005)
        return bytes(buf)

    def close(self):
        if self.h:
            self.k32.CloseHandle(self.h)
            self.h = None

# ---------------------------------------------------------------------------
# Bit-Exact RTL Golden Model + Systolic Trace Builder (Matches Verilog 100%)
# ---------------------------------------------------------------------------
def run_bit_exact_sim(pixels_1024, leaky=0, cls_filter=0):
    img = [[int(pixels_1024[y * 32 + x]) for x in range(32)] for y in range(32)]
    def px(y, x):
        return img[y][x] if (0 <= y < 32 and 0 <= x < 32) else 0

    maps = [[[0] * 32 for _ in range(32)] for _ in range(4)]
    zeros = 0
    total = 32 * 32 * 4
    # Capture a rich representative non-zero pixel patch for the Cycle-by-Cycle Visualizer!
    best_patch = None
    best_energy = -1

    for y in range(32):
        for x in range(32):
            patch = [
                px(y-1,x-1), px(y-1,x), px(y-1,x+1),
                px(y,  x-1), px(y,  x), px(y,  x+1),
                px(y+1,x-1), px(y+1,x), px(y+1,x+1),
            ]
            psums = []
            for c in range(4):
                k = W_CONV[c]
                acc = (patch[0]*k[0][0] + patch[1]*k[0][1] + patch[2]*k[0][2] +
                       patch[3]*k[1][0] + patch[4]*k[1][1] + patch[5]*k[1][2] +
                       patch[6]*k[2][0] + patch[7]*k[2][1] + patch[8]*k[2][2])
                psums.append(acc)
                act = (acc if acc >= 0 else 0) if not leaky else (acc if acc >= 0 else (acc >> 3))
                q = (act >> 1) + (act & 1)
                q = max(-128, min(127, q))
                maps[c][y][x] = q
                if q == 0:
                    zeros += 1
            # Pick a vibrant edge pixel with both positive & negative partial sums!
            if patch[4] > 20 and min(psums) < 0 and max(psums) > 20:
                en = sum(abs(v) for v in psums)
                if en > best_energy:
                    best_energy = en
                    best_patch = (y, x, patch, psums)

    # Exact 4x4 x 4-Ch Spatial Pool (64 INT8 features)
    feats = []
    for gy in range(4):
        for gx in range(4):
            for c in range(4):
                s = 0
                for dy in range(8):
                    row = maps[c][gy*8 + dy]
                    for dx in range(8):
                        s += row[gx*8 + dx]
                feats.append(max(-128, min(127, s >> 6)))

    # Exact Layer-2 Hardware FC (64 -> 36: 0-9 + A-Z, shift=FC_SHIFT, Round-Half-Up)
    raw_fc = []
    logits = []
    for cls in range(NUM_CLASSES):
        acc = B36[cls]
        for k in range(64):
            acc += feats[k] * W36[k][cls]
        raw_fc.append(acc)
        q = (acc >> FC_SHIFT) + ((acc >> (FC_SHIFT - 1)) & 1)
        logits.append(max(-128, min(127, q)))

    if cls_filter == 1:
        c_lo, c_hi = 0, 10
    elif cls_filter == 2:
        c_lo, c_hi = 10, 36
    elif cls_filter == 3:
        c_lo, c_hi = 36, NUM_CLASSES
    else:
        c_lo, c_hi = 0, NUM_CLASSES
    pred = max(range(c_lo, c_hi), key=lambda i: logits[i])
    sparsity = int(round(100.0 * zeros / total))

    # Build representative trace snapshot for the Live Systolic Array Visualizer
    if best_patch is None:
        best_patch = (16, 16, [0]*9, [0, 0, 0, 0])
    py, px_c, patch9, raw4 = best_patch
    act4 = [(v if v >= 0 else 0) if not leaky else (v if v >= 0 else (v >> 3)) for v in raw4]
    q4   = [max(-128, min(127, (v >> 1) + (v & 1))) for v in act4]

    return {
        "source": "SIM",
        "pred": pred,
        "pred_char": LABELS[pred],
        "labels": LABELS,
        "cls_filter": cls_filter,
        "logits": logits,
        "raw_fc": raw_fc,
        "sparsity_pct": sparsity,
        "turbo_active": 1,
        "leaky": leaky,
        "conv_acc_cyc": 18560,
        "conv_act_cyc": 3072,
        "fc_acc_cyc": 3492,
        "pio_cyc": 5481,
        "dma_cyc": 92,
        "turbo_cyc": 22052,
        "maps": [
            [maps[c][y][x] for y in range(32) for x in range(32)]
            for c in range(4)
        ],
        "pooled64": feats,
        "trace_sample": {
            "y": py, "x": px_c, "patch": patch9,
            "raw4": raw4, "act4": act4, "q4": q4
        }
    }

# ---------------------------------------------------------------------------
# Global Serial State & HTTP API Handler
# ---------------------------------------------------------------------------
SER_LOCK = threading.Lock()
SER_CONN = {"port": None, "dev": None}

def fpga_ping(port):
    dev = WinSerial(port, baud=115200, timeout_ms=400)
    try:
        dev.purge()
        dev.write(b"P")
        rsp = dev.read_exact(5)
        if len(rsp) == 5 and rsp[:4] == b"S2S!":
            return True, rsp[4], dev
        dev.close()
        return False, 0, None
    except Exception:
        dev.close()
        return False, 0, None

def fpga_infer(pixels_1024, leaky=0, cls_filter=0):
    with SER_LOCK:
        dev = SER_CONN["dev"]
        if dev is None:
            raise RuntimeError("No Tang Primer 25K connected")
        # Wait briefly if FPGA is finishing a 0.96" LCD redraw from the previous frame
        ready_deadline = time.time() + 0.6
        while time.time() < ready_deadline:
            dev.purge()
            dev.write(b"P")
            pr = dev.read_exact(5)
            if len(pr) == 5 and pr[:4] == b"S2S!":
                break
            time.sleep(0.03)
        dev.purge()
        pkt = bytearray(1026)
        pkt[0] = ord("I")
        pkt[1] = (1 if leaky else 0) | ((cls_filter & 3) << 1)
        for i in range(1024):
            pkt[2 + i] = max(0, min(60, int(pixels_1024[i])))
        dev.write(bytes(pkt))
        expected_len = 6 + NUM_CLASSES + 24 + 4096  # 4162 bytes
        rsp = dev.read_exact(expected_len)
        if len(rsp) != expected_len or rsp[0] != 0xAA or rsp[1] != 0x55:
            raise RuntimeError(f"UART sync error (got {len(rsp)} bytes, expected {expected_len})")

        pred = rsp[2]
        sparsity = rsp[3]
        turbo_act = rsp[4]
        act_leaky = rsp[5]
        logits = list(struct.unpack(f"<{NUM_CLASSES}b", rsp[6:6 + NUM_CLASSES]))
        off_c = 6 + NUM_CLASSES
        conv_acc, conv_act, fc_acc, pio_c, dma_c, turbo_c = struct.unpack("<6I", rsp[off_c:off_c + 24])
        raw_maps = rsp[off_c + 24:expected_len]
        maps = [[0]*1024 for _ in range(4)]
        for i in range(1024):
            b0, b1, b2, b3 = struct.unpack("<4b", raw_maps[i*4:(i+1)*4])
            maps[0][i] = b0; maps[1][i] = b1; maps[2][i] = b2; maps[3][i] = b3

        # Compute exact cycle-by-cycle trace & pooled64 mirror for animation overlay
        sim_aux = run_bit_exact_sim(pixels_1024, leaky, cls_filter)
        return {
            "source": "LIVE FPGA",
            "port": SER_CONN["port"],
            "pred": pred,
            "pred_char": LABELS[pred] if 0 <= pred < NUM_CLASSES else "?",
            "labels": LABELS,
            "cls_filter": cls_filter,
            "logits": logits,
            "raw_fc": sim_aux["raw_fc"],
            "sparsity_pct": sparsity,
            "turbo_active": turbo_act,
            "leaky": act_leaky,
            "conv_acc_cyc": conv_acc,
            "conv_act_cyc": conv_act,
            "fc_acc_cyc": fc_acc,
            "pio_cyc": pio_c,
            "dma_cyc": dma_c,
            "turbo_cyc": turbo_c,
            "maps": maps,
            "pooled64": sim_aux["pooled64"],
            "trace_sample": sim_aux["trace_sample"],
        }

class StudioHandler(http.server.SimpleHTTPRequestHandler):
    def __init__(self, *args, **kwargs):
        super().__init__(*args, directory=APP_DIR, **kwargs)

    def log_message(self, fmt, *args):
        pass  # Keep console clean

    def end_headers(self):
        self.send_header("Cache-Control", "no-store, no-cache, must-revalidate, max-age=0")
        super().end_headers()

    def send_json(self, obj, code=200):
        raw = json.dumps(obj).encode("utf-8")
        self.send_response(code)
        self.send_header("Content-Type", "application/json")
        self.send_header("Content-Length", str(len(raw)))
        self.end_headers()
        self.wfile.write(raw)

    def do_GET(self):
        clean_path = self.path.split("?", 1)[0]
        if clean_path == "/api/ports":
            ports = list_com_ports()
            self.send_json({"ports": ports, "connected": SER_CONN["port"]})
            return
        if clean_path == "/":
            self.path = "/index.html"
        return super().do_GET()

    def do_POST(self):
        ln = int(self.headers.get("Content-Length", "0"))
        body = json.loads(self.rfile.read(ln).decode("utf-8")) if ln > 0 else {}

        if self.path == "/api/connect":
            port = body.get("port", "")
            with SER_LOCK:
                if SER_CONN["dev"]:
                    SER_CONN["dev"].close()
                    SER_CONN["dev"] = None
                    SER_CONN["port"] = None
                if not port or port == "SIM":
                    self.send_json({"ok": True, "mode": "SIM", "port": None})
                    return
                ok, flags, dev = fpga_ping(port)
                if ok:
                    SER_CONN["dev"] = dev
                    SER_CONN["port"] = port
                    self.send_json({"ok": True, "mode": "FPGA", "port": port, "flags": flags})
                else:
                    self.send_json({"ok": False, "error": f"{port} did not answer Spec2Signoff 'S2S!' handshake. Flash tang_primer_25k_soc.fs first."}, 200)
            return

        if self.path == "/api/infer":
            pixels = body.get("pixels", [0] * 1024)
            leaky = 1 if body.get("leaky", 0) else 0
            cls_filter = int(body.get("cls_filter", 0)) & 3
            use_fpga = (SER_CONN["dev"] is not None) and (body.get("force_sim", False) is False)
            try:
                if use_fpga:
                    res = fpga_infer(pixels, leaky, cls_filter)
                else:
                    res = run_bit_exact_sim(pixels, leaky, cls_filter)
                self.send_json({"ok": True, "data": res})
            except Exception as e:
                # Auto-fallback with clear warning if cable unplugged mid-session
                res = run_bit_exact_sim(pixels, leaky, cls_filter)
                res["warning"] = str(e)
                self.send_json({"ok": True, "data": res})
            return

        self.send_json({"ok": False, "error": "Unknown endpoint"}, 404)

def launch_window(url):
    time.sleep(0.6)
    for exe in (
        r"C:\Program Files (x86)\Microsoft\Edge\Application\msedge.exe",
        r"C:\Program Files\Microsoft\Edge\Application\msedge.exe",
        r"C:\Program Files\Google\Chrome\Application\chrome.exe",
        shutil.which("msedge"),
        shutil.which("chrome"),
    ):
        if exe and os.path.exists(exe):
            try:
                subprocess.Popen([exe, f"--app={url}", "--window-size=1360,860"])
                return
            except Exception:
                pass
    webbrowser.open(url)

if __name__ == "__main__":
    port = 8765
    if "--port" in sys.argv:
        idx = sys.argv.index("--port")
        if idx + 1 < len(sys.argv):
            port = int(sys.argv[idx + 1])
    no_browser = "--no-browser" in sys.argv
    socketserver.ThreadingTCPServer.allow_reuse_address = True
    httpd = socketserver.ThreadingTCPServer(("127.0.0.1", port), StudioHandler)
    url = f"http://127.0.0.1:{port}/?v={int(time.time())}"
    print("================================================================")
    print("  Spec2Signoff — Tang Primer 25K Live AI Accelerator Studio")
    print(f"  Running at: {url}  (Press Ctrl+C to stop)")
    print("================================================================")
    if not no_browser:
        threading.Thread(target=launch_window, args=(url,), daemon=True).start()
    try:
        httpd.serve_forever()
    except KeyboardInterrupt:
        print("\nShutting down Studio server...")
        httpd.server_close()
