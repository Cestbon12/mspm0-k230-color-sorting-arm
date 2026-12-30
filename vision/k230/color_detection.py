# 亚博 K230：红绿蓝色块识别 + UART 观测数据输出。
# 先在 CanMV IDE K230 运行；阈值必须用现场木块和光照校准。
import os
import sys
import time
import gc
from media.sensor import Sensor
from media.display import Display
from media.media import MediaManager

# ---------- 用户配置 ----------
WIDTH = 640
HEIGHT = 480
USE_LCD = True       # False：只显示到 IDE；True：K230 屏幕与电脑 CanMV IDE 同步实时显示
UART_ENABLED = True  # 已与 MSPM0G3507 联调完成，在 CanMV IDE 直接运行即可同步发坐标给主控
BAUDRATE = 115200

# 亚博官方 K230 视觉模块 USB 旁通信口：UART1，GPIO9=TX、GPIO10=RX。
# 不适用于所有品牌/版本的 K230；实物需核对。
TX_PIN = 9
RX_PIN = 10

# LAB 顺序：(L最小, L最大, A最小, A最大, B最小, B最大)。
# 2026-12-10 实机抗顶光反光标定阈值（保留泛白红/绿/蓝检出，同时天然过滤黄/原木/黑/白背景）。
COLOR_THRESHOLDS = (
    (10, 82, 22, 72, 10, 52),      # 红：ID 1（保留顶光泛白红块，排除亮黄/原木/白/黑）
    (10, 90, -64, -10, -2, 48),    # 绿：ID 2（抗强光反光泛白 + 夜间阴影，排除亮黄）
    (8, 88, -14, 38, -72, -14),    # 蓝：ID 3（抗顶光泛白，排除暖色/原木/白/黑）
)
COLOR_NAMES = ("RED", "GREEN", "BLUE")
DRAW_COLORS = ((255, 0, 0), (0, 255, 0), (0, 128, 255))
ROI = (12, 95, 528, 380)    # 右沿收至 x=540 屏蔽右侧绿区露边与右下角机臂绿反光(562,467)，保留下沿 y=475 覆盖近边木块
MIN_PIXELS = 220            # 兼容黄框边缘与抬头远距小目标，同时滤除细碎噪点
MIN_AREA = 320              # 外接矩形面积
MIN_FILL_RATIO = 0.28       # 容忍顶面局部高光反光空洞
MAX_PIXELS = 24000          # 排除大面积背景色块
SPLIT_DIM_PX = 115          # 单块高点约 65~100 px；超过此尺寸判定为两块紧挨
LOCK_RADIUS_PX = 180        # 同色多块粘性锁定半径（覆盖高速单步转角位移，防止在两块间来回跳）
LOCK_HOLD_MS = 1500         # 锁定记忆保持时间（转动期间不丢锁）
STABLE_FRAMES = 3
STABLE_MS = 120
MAX_CENTER_DRIFT = 20       # 相对本轮稳定窗口起点的像素位移（抗机械臂余振，拒绝运动闪影）
MAX_FRAME_GAP_MS = 500      # 采集长时间停顿后重新积累稳定帧
SEND_INTERVAL_MS = 65       # 提速至 ~15 Hz 上报，显著缩短主控对准与扫描等待时间
WARMUP_MS = 2000

# ---------- 响应速度模式 ----------
# 摄像头装在夹爪上，机械臂一动画面就变，所以「多快出结果」和「多稳」是矛盾的，
# 按阶段切换：
#   False = 搜索模式。木块静止，宁可慢一点也要稳。门槛 5 帧 / 250 ms。
#           用于「回到观察姿态 → 看清桌面 → 决定夹哪块」。
#   True  = 跟踪模式。机械臂正在动，需要快速反馈。门槛降到 2 帧 / 60 ms，
#           发送间隔 50 ms，容忍更大位移。代价是坐标抖动变大，
#           只适合「对准阶段」边走边调，不适合做最终夹取判定。
TRACK_MODE = False
if TRACK_MODE:
    STABLE_FRAMES = 2
    STABLE_MS = 60
    MAX_CENTER_DRIFT = 24
    MAX_FRAME_GAP_MS = 200
    SEND_INTERVAL_MS = 50

# 多色同时稳定时，按这个顺序挑一个上报。
# (0,1,2) = 红 > 绿 > 蓝。想改成"蓝优先"就写 (2,0,1)。
PRIORITY = (0, 1, 2)

# 云台当前角度。02 版是固定视角不控云台，所以填死 90。
# 换成 scan_color.py 那种会转云台的版本时，这里要传实时角度。
PAN_FIXED = 90
TILT_FIXED = 90


class StableTarget:
    """只做稳定性筛选，不代表已经确认物体材质或可以安全抓取。"""
    # 随臂摄像头：图像稳定不等于机械臂停稳，STM32 需另行确认观察姿态。
    def __init__(self):
        self.reset()

    def reset(self):
        self.anchor = None
        self.count = 0
        self.since = 0
        self.last_seen = 0

    def update(self, target, now):
        # target = (颜色ID, cx, cy, pixels)
        if target is None:
            self.reset()
            return None
        same = self.anchor is not None and target[0] == self.anchor[0]
        if same:
            dx = target[1] - self.anchor[1]
            dy = target[2] - self.anchor[2]
            same = (dx * dx + dy * dy <= MAX_CENTER_DRIFT ** 2
                    and time.ticks_diff(now, self.last_seen) <= MAX_FRAME_GAP_MS)
        if not same:
            self.anchor = target
            self.count = 1
            self.since = now
        else:
            self.count = min(self.count + 1, STABLE_FRAMES)
        self.last_seen = now
        if self.count >= STABLE_FRAMES and time.ticks_diff(now, self.since) >= STABLE_MS:
            return target
        return None


def make_packet(seq, pan, tilt, targets):
    """全景上报帧：三色各占一个槽位，没看到就填 -1,-1,0。

    格式 @T,seq,pan,tilt,rx,ry,rp,gx,gy,gp,bx,by,bp*XX\\r\\n
    targets = [红, 绿, 蓝]，每项是 (颜色ID, cx, cy, pixels) 或 None
    """
    parts = ["T", str(seq), str(pan), str(tilt)]
    for i in range(3):
        t = targets[i] if targets is not None else None
        if t is None:
            parts.append("-1")
            parts.append("-1")
            parts.append("0")
        else:
            parts.append(str(t[1]))
            parts.append(str(t[2]))
            parts.append(str(t[3]))
    body = ",".join(parts)
    checksum = 0
    for v in body.encode("ascii"):
        checksum ^= v
    return ("@%s*%02X\r\n" % (body, checksum)).encode("ascii")


def detect_all(img, locks, now):
    """三色各自独立检测，带紧挨双块自动拆分 + 粘性居中锁定。

    解决两个现场核心痛点：
      1. 两个同色木块挨得很近连成一个大色块时，不再把中心落到两块之间的空隙，
         而是自动拆成左右/前后两个真实单块中心；
      2. 视野中出现多块同色木块时，优先粘性锁定上一帧追踪的那一块（首次选离中心 320 最近的一块），
         不再按像素大小在两块之间来回跳变。
    """
    per_color = [None, None, None]
    detections = []
    center_x = WIDTH // 2
    lock_r2 = LOCK_RADIUS_PX * LOCK_RADIUS_PX

    for index, threshold in enumerate(COLOR_THRESHOLDS):
        blobs = img.find_blobs([threshold], roi=ROI,
                               pixels_threshold=MIN_PIXELS,
                               area_threshold=MIN_AREA, merge=False)
        candidates = []
        for blob in blobs:
            pixels = blob.pixels()
            bw = blob.w()
            bh = blob.h()
            box_area = bw * bh
            if pixels > MAX_PIXELS or pixels < MIN_FILL_RATIO * box_area:
                continue
            if bw > 165 and bh > 165:
                continue
            detections.append((index, blob))
            if bw > SPLIT_DIM_PX and bw * 100 > bh * 130:
                half_px = max(MIN_PIXELS, pixels // 2)
                candidates.append((index + 1, blob.x() + bw // 4, blob.cy(), half_px))
                candidates.append((index + 1, blob.x() + (3 * bw) // 4, blob.cy(), half_px))
            elif bh > SPLIT_DIM_PX and bh * 100 > bw * 130:
                half_px = max(MIN_PIXELS, pixels // 2)
                candidates.append((index + 1, blob.cx(), blob.y() + bh // 4, half_px))
                candidates.append((index + 1, blob.cx(), blob.y() + (3 * bh) // 4, half_px))
            elif bw > SPLIT_DIM_PX and bh > SPLIT_DIM_PX:
                # 两块对角紧挨：拆 2x2 子区各自找实心块，绝不落到空隙
                hw = bw // 2
                hh = bh // 2
                sub_found = 0
                for qx, qy in ((blob.x(), blob.y()), (blob.x() + hw, blob.y()),
                               (blob.x(), blob.y() + hh), (blob.x() + hw, blob.y() + hh)):
                    sblobs = img.find_blobs([threshold], roi=(qx, qy, hw, hh),
                                            pixels_threshold=MIN_PIXELS,
                                            area_threshold=MIN_AREA // 2, merge=False)
                    if sblobs:
                        sb = sblobs[0]
                        for b in sblobs[1:]:
                            if b.pixels() > sb.pixels():
                                sb = b
                        candidates.append((index + 1, sb.cx(), sb.cy(), sb.pixels()))
                        sub_found += 1
                if sub_found == 0:
                    candidates.append((index + 1, blob.cx(), blob.cy(), pixels))
            else:
                candidates.append((index + 1, blob.cx(), blob.cy(), pixels))

        best = None
        if candidates:
            lk = locks[index]
            if lk is not None and time.ticks_diff(now, lk[2]) <= LOCK_HOLD_MS:
                lx, ly = lk[0], lk[1]
                best_d2 = lock_r2 + 1
                for cand in candidates:
                    dx = cand[1] - lx
                    dy = cand[2] - ly
                    d2 = dx * dx + dy * dy
                    if d2 <= lock_r2 and d2 < best_d2:
                        best_d2 = d2
                        best = cand
            if best is None:
                best_dx = 999999
                best_cy = -1
                for cand in candidates:
                    cdx = abs(cand[1] - center_x)
                    if cdx < best_dx or (cdx == best_dx and cand[2] > best_cy):
                        best_dx = cdx
                        best_cy = cand[2]
                        best = cand
            locks[index] = (best[1], best[2], now)
        elif locks[index] is not None and time.ticks_diff(now, locks[index][2]) > LOCK_HOLD_MS:
            locks[index] = None
        per_color[index] = best
    return per_color, detections


def main():
    sensor = None
    uart = None
    fpioa = None  # 保持引脚配置对象的生命周期
    seq = 0
    # 三色各一个稳定判定器 + 粘性追踪锁，互不干扰
    trackers = [StableTarget(), StableTarget(), StableTarget()]
    locks = [None, None, None]
    try:
        print("Board:", os.uname())
        print("UART_ENABLED:", UART_ENABLED)
        if UART_ENABLED:
            from machine import UART, FPIOA
            fpioa = FPIOA()
            fpioa.set_function(TX_PIN, FPIOA.UART1_TXD, ie=0, oe=1)
            fpioa.set_function(RX_PIN, FPIOA.UART1_RXD, ie=1, oe=0)
            uart = UART(UART.UART1, baudrate=BAUDRATE, bits=UART.EIGHTBITS,
                        parity=UART.PARITY_NONE, stop=UART.STOPBITS_ONE)

        sensor = Sensor(width=WIDTH, height=HEIGHT)
        sensor.reset()
        sensor.set_framesize(width=WIDTH, height=HEIGHT)
        sensor.set_pixformat(Sensor.RGB565)
        if USE_LCD:
            Display.init(Display.ST7701, to_ide=True)
        else:
            Display.init(Display.VIRT, width=WIDTH, height=HEIGHT, fps=30)
        MediaManager.init()
        sensor.run()
        start = time.ticks_ms()
        last_send = start
        frame_count = 0
        while True:
            os.exitpoint()
            img = sensor.snapshot()
            now = time.ticks_ms()
            warming_up = time.ticks_diff(now, start) < WARMUP_MS
            if warming_up:
                per_color = [None, None, None]
                detections = []
                for t in trackers:
                    t.reset()
                locks = [None, None, None]
                stables = [None, None, None]
            else:
                per_color, detections = detect_all(img, locks, now)
                stables = [trackers[i].update(per_color[i], now) for i in range(3)]

            # 多色同时稳定时按 PRIORITY 挑一个上报
            stable = None
            for i in PRIORITY:
                if stables[i] is not None:
                    stable = stables[i]
                    break

            # 持续发送全景观测帧；某色没有稳定目标就填 -1，不沿用旧坐标。
            if time.ticks_diff(now, last_send) >= SEND_INTERVAL_MS:
                packet = make_packet(seq, PAN_FIXED, TILT_FIXED, stables)
                if uart is not None:
                    sent = uart.write(packet)
                    if sent != len(packet):
                        raise RuntimeError("UART incomplete write: %s" % sent)
                print(packet.decode("ascii").strip())
                seq = (seq + 1) & 0xFFFF
                last_send = now

            img.draw_rectangle(ROI, color=(255, 255, 0), thickness=2)
            for index, blob in detections:
                color = DRAW_COLORS[index]
                img.draw_rectangle(blob.rect(), color=color, thickness=2)
                img.draw_cross(blob.cx(), blob.cy(), color=color, thickness=2)
                img.draw_string_advanced(blob.x(), max(0, blob.y() - 24), 20,
                                         COLOR_NAMES[index], color=color)
            for i in range(3):
                if per_color[i] is not None:
                    img.draw_circle(per_color[i][1], per_color[i][2], 12,
                                    color=(255, 255, 255), thickness=2)

            # 三色各自的实时状态，哪一色卡住了一眼就能看出来
            for i in range(3):
                if per_color[i] is None:
                    mark = "  ---"
                elif stables[i] is not None:
                    mark = "%5dpx  OK" % per_color[i][3]
                else:
                    mark = "%5dpx  .." % per_color[i][3]
                img.draw_string_advanced(8, 96 + i * 26, 20,
                                         "%s %s" % (COLOR_NAMES[i], mark),
                                         color=DRAW_COLORS[i])

            if stable is not None:
                img.draw_cross(stable[1], stable[2], color=(255, 255, 255),
                               size=20, thickness=3)
                status = "VALID: " + COLOR_NAMES[stable[0] - 1]
            else:
                status = "WARMUP" if warming_up else "WAIT: no stable target"
            img.draw_string_advanced(0, 0, 24, status, color=(255, 255, 255))
            # 右上角标出当前速度模式，免得调参时忘了自己开的是哪个
            img.draw_string_advanced(WIDTH - 90, 4, 20,
                                     "TRACK" if TRACK_MODE else "SEARCH",
                                     color=(255, 255, 0))
            Display.show_image(img)
            frame_count += 1
            if frame_count % 30 == 0:
                gc.collect()
    except KeyboardInterrupt:
        print("Stopped")
    except Exception as exc:
        sys.print_exception(exc)
    finally:
        if uart is not None:
            try:
                uart.write(make_packet(seq, PAN_FIXED, TILT_FIXED, None))
            except Exception:
                pass
        for label, action in (
            ("sensor", sensor.stop if sensor else None),
            ("display", Display.deinit),
            ("media", MediaManager.deinit),
            ("uart", uart.deinit if uart else None),
        ):
            if action:
                try:
                    action()
                except Exception as exc:
                    print("Cleanup", label, exc)
        time.sleep_ms(100)


if __name__ == "__main__":
    main()
