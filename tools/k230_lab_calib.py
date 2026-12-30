"""PC-driven zero-stress K230 LAB color calibration over MicroPython Raw REPL (COM7).

Runs completely in K230 RAM without modifying any files on K230's SD card.
Saves calibration state and JPEG previews under docs/calibration/.
"""
from pathlib import Path
import argparse
import base64
import json
import sys
import time

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "tools/python_deps"))
import serial

CALIB_DIR = ROOT / "docs/calibration"
STATE_FILE = CALIB_DIR / "k230_calib_state.json"

K230_COMMON = r'''
import os, sys, time, gc, ubinascii
from media.sensor import Sensor
from media.display import Display
from media.media import MediaManager

WIDTH = 640
HEIGHT = 480
BOX = (190, 110, 260, 260)

def clamp(v, lo, hi):
    if v < lo: return lo
    if v > hi: return hi
    return v

def median_of(vals):
    if not vals: return 0
    s = sorted(vals)
    n = len(s)
    return s[n // 2] if (n % 2 == 1) else (s[n // 2 - 1] + s[n // 2]) // 2

def init_cam():
    sensor = Sensor(width=WIDTH, height=HEIGHT)
    sensor.reset()
    sensor.set_framesize(width=WIDTH, height=HEIGHT)
    sensor.set_pixformat(Sensor.RGB565)
    lcd_ok = False
    try:
        Display.init(Display.ST7701, to_ide=False)
        lcd_ok = True
    except Exception:
        Display.init(Display.VIRT, width=WIDTH, height=HEIGHT, fps=30)
    MediaManager.init()
    sensor.run()
    # Warm up AE/AWB
    img = None
    for _ in range(18):
        img = sensor.snapshot()
        Display.show_image(img)
    return sensor, lcd_ok

def cleanup_cam(sensor):
    if sensor is not None:
        try: sensor.stop()
        except Exception: pass
    try: Display.deinit()
    except Exception: pass
    try: MediaManager.deinit()
    except Exception: pass
    time.sleep_ms(100)

def emit_jpeg(img):
    try:
        small = img.copy(x_scale=0.5, y_scale=0.5)
        jpg = small.compress(quality=65)
        raw = jpg.bytearray() if hasattr(jpg, 'bytearray') else bytes(jpg)
        b64 = ubinascii.b2a_base64(raw).decode('ascii').replace('\n', '')
        print('JPEG_BEGIN')
        for i in range(0, len(b64), 200):
            print(b64[i:i+200])
        print('JPEG_END')
    except Exception as e:
        print('JPEG_ERR:', e)
'''


def run_k230_code(port_name: str, code: str, timeout_s: float = 18.0) -> str:
    ser = serial.Serial(port_name, 115200, timeout=0.05, write_timeout=3.0)
    try:
        ser.reset_input_buffer()
        ser.write(b"\x03\x03")
        ser.flush()
        time.sleep(0.25)
        ser.read(ser.in_waiting or 1024)
        ser.write(b"\x01")
        ser.flush()
        buf = b""
        dl = time.monotonic() + 3.0
        while time.monotonic() < dl:
            buf += ser.read(ser.in_waiting or 1)
            if b"raw REPL" in buf and b">" in buf:
                break
            time.sleep(0.03)
        if b"raw REPL" not in buf:
            raise RuntimeError(f"Failed to enter K230 raw REPL on {port_name}: {buf!r}")

        raw = code.encode("utf-8")
        for i in range(0, len(raw), 256):
            ser.write(raw[i:i + 256])
            ser.flush()
            time.sleep(0.015)
        ser.write(b"\x04")
        ser.flush()

        # Expect 'OK'
        ack = b""
        dl = time.monotonic() + 3.0
        while time.monotonic() < dl and len(ack) < 2:
            ack += ser.read(2 - len(ack))
        if ack != b"OK":
            raise RuntimeError(f"Bad raw REPL exec ACK: {ack!r}")

        out = bytearray()
        dl = time.monotonic() + timeout_s
        while time.monotonic() < dl:
            chunk = ser.read(ser.in_waiting or 128)
            if chunk:
                out.extend(chunk)
                if out.count(b"\x04") >= 2:
                    break
            else:
                time.sleep(0.02)

        parts = out.split(b"\x04")
        stdout_text = parts[0].decode("utf-8", errors="replace")
        stderr_text = parts[1].decode("utf-8", errors="replace") if len(parts) > 1 else ""
        if stderr_text.strip():
            raise RuntimeError(f"K230 exception:\n{stderr_text}")
        return stdout_text
    finally:
        try:
            ser.write(b"\x03\x02")
            ser.flush()
        except Exception:
            pass
        ser.close()


def extract_jpeg_and_json(output: str, preview_path: Path):
    lines = output.splitlines()
    in_jpg = False
    b64_chunks = []
    result_obj = None
    plain_lines = []
    for ln in lines:
        s = ln.strip()
        if s == "JPEG_BEGIN":
            in_jpg = True
            continue
        if s == "JPEG_END":
            in_jpg = False
            continue
        if in_jpg:
            b64_chunks.append(s)
        elif s.startswith("JSON_RESULT:"):
            result_obj = json.loads(s[len("JSON_RESULT:"):])
        elif s:
            plain_lines.append(s)
    if b64_chunks:
        preview_path.parent.mkdir(parents=True, exist_ok=True)
        preview_path.write_bytes(base64.b64decode("".join(b64_chunks)))
    return result_obj, plain_lines


def load_state():
    if STATE_FILE.exists():
        return json.loads(STATE_FILE.read_text(encoding="utf-8"))
    return {"thresholds": {}}


def save_state(state):
    CALIB_DIR.mkdir(parents=True, exist_ok=True)
    STATE_FILE.write_text(json.dumps(state, indent=2) + "\n", encoding="utf-8")


def step_bg(port: str):
    code = K230_COMMON + r'''
import ujson
sensor = None
try:
    sensor, lcd_ok = init_cam()
    ls, as_, bs, lsd, asd, bsd = [], [], [], [], [], []
    img = None
    for _ in range(15):
        img = sensor.snapshot()
        st = img.get_statistics(roi=BOX)
        ls.append(st.l_median()); as_.append(st.a_median()); bs.append(st.b_median())
        lsd.append(st.l_stdev()); asd.append(st.a_stdev()); bsd.append(st.b_stdev())
        img.draw_rectangle(BOX, color=(255, 255, 0), thickness=3)
        img.draw_cross(320, 240, color=(255, 255, 0), size=16, thickness=2)
        Display.show_image(img)
    lm, am, bm = median_of(ls), median_of(as_), median_of(bs)
    dl = max(16, int(3.0 * median_of(lsd) + 0.5))
    da = max(12, int(3.0 * median_of(asd) + 0.5))
    db = max(12, int(3.0 * median_of(bsd) + 0.5))
    bg_thresh = [
        clamp(lm - dl, 0, 100), clamp(lm + dl, 0, 100),
        clamp(am - da, -128, 127), clamp(am + da, -128, 127),
        clamp(bm - db, -128, 127), clamp(bm + db, -128, 127),
    ]
    print('JSON_RESULT:' + ujson.dumps({
        'lcd_ok': lcd_ok,
        'bg_median': [lm, am, bm],
        'bg_stdev': [median_of(lsd), median_of(asd), median_of(bsd)],
        'bg_thresh': bg_thresh,
    }))
    emit_jpeg(img)
finally:
    cleanup_cam(sensor)
'''
    out = run_k230_code(port, code)
    res, logs = extract_jpeg_and_json(out, CALIB_DIR / "k230_preview_bg.jpg")
    for ln in logs:
        print(ln)
    if not res:
        raise RuntimeError("No JSON_RESULT from K230 bg step")
    state = load_state()
    state["bg"] = res
    save_state(state)
    print("SAVED_BG:", json.dumps(res, indent=2))
    print("PREVIEW:", CALIB_DIR / "k230_preview_bg.jpg")


def step_color(port: str, name: str, bg_tol_scale: float):
    state = load_state()
    if "bg" not in state:
        raise RuntimeError("Run --step bg first!")
    bg_t = tuple(state["bg"]["bg_thresh"])
    draw_map = {"RED": (255, 40, 40), "GREEN": (40, 220, 40), "BLUE": (60, 140, 255)}
    draw_rgb = draw_map[name]
    # Optionally adjust BG tolerance if needed
    lm, am, bm = state["bg"]["bg_median"]
    lsd, asd, bsd = state["bg"]["bg_stdev"]
    dl = max(int(16 * bg_tol_scale), int(3.0 * lsd * bg_tol_scale + 0.5))
    da = max(int(12 * bg_tol_scale), int(3.0 * asd * bg_tol_scale + 0.5))
    db = max(int(12 * bg_tol_scale), int(3.0 * bsd * bg_tol_scale + 0.5))
    bg_t = (
        max(0, min(100, lm - dl)), max(0, min(100, lm + dl)),
        max(-128, min(127, am - da)), max(-128, min(127, am + da)),
        max(-128, min(127, bm - db)), max(-128, min(127, bm + db)),
    )

    code = K230_COMMON + f'''
import ujson
BG_THRESH = {bg_t!r}
NAME = {name!r}
DRAW_RGB = {draw_rgb!r}
sensor = None
try:
    sensor, lcd_ok = init_cam()
    ls, as_, bs, lsd, asd, bsd, px_list = [], [], [], [], [], [], []
    last_rect = None
    img = None
    for _ in range(18):
        img = sensor.snapshot()
        blobs = img.find_blobs([BG_THRESH], roi=BOX, invert=True,
                               pixels_threshold=180, area_threshold=260, merge=True)
        best = None
        for b in blobs:
            if b.pixels() > (BOX[2] * BOX[3] * 85 // 100):
                continue
            if best is None or b.pixels() > best.pixels():
                best = b
        if best is not None:
            rx, ry, rw, rh = best.rect()
            ix = rx + rw // 6
            iy = ry + rh // 6
            iw = max(8, rw - (rw // 3))
            ih = max(8, rh - (rh // 3))
            core = (ix, iy, iw, ih)
            st = img.get_statistics(roi=core)
            ls.append(st.l_median()); as_.append(st.a_median()); bs.append(st.b_median())
            lsd.append(st.l_stdev()); asd.append(st.a_stdev()); bsd.append(st.b_stdev())
            px_list.append(best.pixels())
            last_rect = (rx, ry, rw, rh)
            img.draw_rectangle(last_rect, color=DRAW_RGB, thickness=3)
            img.draw_rectangle(core, color=(255, 255, 255), thickness=1)
        img.draw_rectangle(BOX, color=(255, 255, 0), thickness=2)
        Display.show_image(img)

    if len(ls) < 5:
        print('JSON_RESULT:' + ujson.dumps({{'ok': False, 'valid_frames': len(ls), 'bg_thresh': list(BG_THRESH)}}))
        emit_jpeg(img)
    else:
        lm, am, bm = median_of(ls), median_of(as_), median_of(bs)
        sl, sa, sb = median_of(lsd), median_of(asd), median_of(bsd)
        hl = max(14, int(2.8 * sl + 0.5))
        ha = max(11, int(2.8 * sa + 0.5))
        hb = max(11, int(2.8 * sb + 0.5))
        thresh = [
            clamp(lm - hl, 0, 100), clamp(lm + hl, 0, 100),
            clamp(am - ha, -128, 127), clamp(am + ha, -128, 127),
            clamp(bm - hb, -128, 127), clamp(bm + hb, -128, 127),
        ]
        # Verify on a fresh snapshot across full 640x480 frame
        vimg = sensor.snapshot()
        vblobs = vimg.find_blobs([tuple(thresh)], pixels_threshold=200, area_threshold=300, merge=False)
        vinfo = []
        for vb in vblobs:
            vimg.draw_rectangle(vb.rect(), color=DRAW_RGB, thickness=3)
            vimg.draw_cross(vb.cx(), vb.cy(), color=DRAW_RGB, thickness=2)
            vinfo.append({{'cx': vb.cx(), 'cy': vb.cy(), 'px': vb.pixels(), 'rect': list(vb.rect())}})
        vimg.draw_rectangle(BOX, color=(255, 255, 0), thickness=2)
        Display.show_image(vimg)
        print('JSON_RESULT:' + ujson.dumps({{
            'ok': True,
            'name': NAME,
            'valid_frames': len(ls),
            'median_pixels': median_of(px_list),
            'core_median': [lm, am, bm],
            'core_stdev': [sl, sa, sb],
            'threshold': thresh,
            'full_frame_matches': vinfo,
        }}))
        emit_jpeg(vimg)
finally:
    cleanup_cam(sensor)
'''
    out = run_k230_code(port, code)
    preview = CALIB_DIR / f"k230_preview_{name.lower()}.jpg"
    res, logs = extract_jpeg_and_json(out, preview)
    for ln in logs:
        print(ln)
    if not res:
        raise RuntimeError(f"No JSON_RESULT for {name}")
    if res.get("ok"):
        state["thresholds"][name] = res
        save_state(state)
    print(f"RESULT_{name}:", json.dumps(res, indent=2))
    print("PREVIEW:", preview)


def step_verify(port: str):
    state = load_state()
    ts = state.get("thresholds", {})
    for k in ("RED", "GREEN", "BLUE"):
        if k not in ts:
            raise RuntimeError(f"Missing calibrated threshold for {k}")
    thresholds = (
        tuple(ts["RED"]["threshold"]),
        tuple(ts["GREEN"]["threshold"]),
        tuple(ts["BLUE"]["threshold"]),
    )
    code = K230_COMMON + f'''
import ujson
THRESHOLDS = {thresholds!r}
NAMES = ('RED', 'GREEN', 'BLUE')
DRAW = ((255, 40, 40), (40, 220, 40), (60, 140, 255))
sensor = None
try:
    sensor, lcd_ok = init_cam()
    hits = [0, 0, 0]
    last_best = [None, None, None]
    img = None
    for _ in range(20):
        img = sensor.snapshot()
        frame_best = [None, None, None]
        for idx, th in enumerate(THRESHOLDS):
            blobs = img.find_blobs([th], pixels_threshold=250, area_threshold=400, merge=False)
            best = None
            for b in blobs:
                px = b.pixels()
                area = b.w() * b.h()
                if px > (WIDTH * HEIGHT // 2) or px < 0.35 * area:
                    continue
                if best is None or px > best[2]:
                    best = (b.cx(), b.cy(), px, list(b.rect()))
            if best is not None:
                hits[idx] += 1
                frame_best[idx] = best
                img.draw_rectangle(tuple(best[3]), color=DRAW[idx], thickness=3)
                img.draw_cross(best[0], best[1], color=DRAW[idx], thickness=2)
        last_best = frame_best
        Display.show_image(img)
    parts = ['T', '1', '90', '90']
    for i in range(3):
        b = last_best[i]
        if b is None:
            parts.extend(['-1', '-1', '0'])
        else:
            parts.extend([str(b[0]), str(b[1]), str(b[2])])
    body = ','.join(parts)
    chk = 0
    for c in body.encode('ascii'):
        chk ^= c
    pkt = '@%s*%02X' % (body, chk)
    print('JSON_RESULT:' + ujson.dumps({{
        'frames': 20,
        'hits': {{'RED': hits[0], 'GREEN': hits[1], 'BLUE': hits[2]}},
        'last_best': {{'RED': last_best[0], 'GREEN': last_best[1], 'BLUE': last_best[2]}},
        'sample_packet': pkt,
        'thresholds': [list(t) for t in THRESHOLDS],
    }}))
    emit_jpeg(img)
finally:
    cleanup_cam(sensor)
'''
    out = run_k230_code(port, code)
    preview = CALIB_DIR / "k230_preview_verify.jpg"
    res, logs = extract_jpeg_and_json(out, preview)
    for ln in logs:
        print(ln)
    print("VERIFY_RESULT:", json.dumps(res, indent=2))
    print("PREVIEW:", preview)


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("--port", default="COM7")
    p.add_argument("--step", choices=["bg", "color", "verify"], required=True)
    p.add_argument("--name", choices=["RED", "GREEN", "BLUE"], default="RED")
    p.add_argument("--bg-tol-scale", type=float, default=1.0)
    args = p.parse_args()
    if args.step == "bg":
        step_bg(args.port)
    elif args.step == "color":
        step_color(args.port, args.name, args.bg_tol_scale)
    elif args.step == "verify":
        step_verify(args.port)


if __name__ == "__main__":
    main()
