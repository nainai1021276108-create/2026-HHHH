# ZLMV H7 PLUS • 白色槽中的钢球 • 单文件，可直接用 OpenMV IDE 运行
# 初次调试先打开 00_preview.py，调整到整条槽都在画面里。下面是起调值，需按实拍修改。
A = (26, 122)                 # 钢球在负端标记处时的球心像素 (x, y)
B = (300, 121)                # 钢球在正端标记处时的球心像素，竖槽也可用
TARGET = (162, 120)           # 要保持的球心位置，放球实测，不要求是图像中心
HALF_WIDTH = 9               # 允许球心偏离槽轴线的最大距离，单位像素
MIN_D, MAX_D = 3, 18          # 球像直径范围，单位像素
DARK_MAX = 180               # 灰度 0 为黑，255 为白。漏检深色球可稍增，误检阴影则减小
EMPTY_REF = False             # True 用空槽背景差分。必须空槽启动，看到画面后再放球
DIFF_MIN = 20                 # 差分模式中前后亮度至少相差多少才作为候选
MAX_JUMP = 42                 # 相邻两帧球心最大合理位移，跳变时先重新确认
SEND_UART = True              # 只有 USB 时也可以开着，P4 不接线即可
OVERLAY = True                # 画辅助线和结果，识别在绘图前完成
PRINT_MS = 250                # IDE 终端输出间隔，设 0 关闭

# 以下几何与打包函数不依赖硬件，也可由电脑测试。
DX, DY = B[0] - A[0], B[1] - A[1]
L2 = DX*DX + DY*DY            # 轴线长度平方，避免斜槽只读 x 坐标
if L2 < 400 or not (1 <= MIN_D < MAX_D <= 255 and HALF_WIDTH > 0):
    raise ValueError("Check A, B, MIN_D, MAX_D and HALF_WIDTH")
for x0, y0 in (A, B, TARGET):
    if not (0 <= x0 < 320 and 0 <= y0 < 240):
        raise ValueError("Calibration outside QVGA")
L = L2 ** 0.5
CENTER = (TARGET[0]-A[0])*DX + (TARGET[1]-A[1])*DY
if not (0 <= CENTER <= L2) or abs((TARGET[0]-A[0])*DY-(TARGET[1]-A[1])*DX) > HALF_WIDTH*L:
    raise ValueError("TARGET must be on the track")
margin = HALF_WIDTH + MAX_D//2 + 2
left, top = max(0, min(A[0], B[0])-margin), max(0, min(A[1], B[1])-margin)
ROI = (left, top, min(320, max(A[0], B[0])+margin+1)-left,
       min(240, max(A[1], B[1])+margin+1)-top)   # 限制搜索区域，避免在整幅图找球

def detect(blobs, previous):
    best, score, second = None, -9999, -9999
    for b in blobs:
        w, h = b.w(), b.h()
        if min(w, h) < MIN_D or max(w, h) > MAX_D or min(w, h)*10 < max(w, h)*6:
            continue                              # 去除刻度、长边和过大的阴影
        fill = b.pixels()*100//(w*h)
        if fill < 24 or fill > 95:
            continue                              # 排除稀疏杂点和实心方块
        x, y = b.x()+w//2, b.y()+h//2             # 反光会偏移灰度质心，使用外框中心
        u, v = x-A[0], y-A[1]
        along, across = u*DX+v*DY, abs(u*DY-v*DX)/L
        if not 0 <= along <= L2 or across > HALF_WIDTH:
            continue                              # 球心还须落在标定线段两侧的窄带内
        d = (w+h)//2
        rank = 100 - abs(w-h)*60//d - abs(fill-68)//2 - int(35*across/HALF_WIDTH)
        if previous:
            distance = abs(x-previous[0])+abs(y-previous[1])
            rank -= min(distance, 90)             # 优先连续位置
        if rank > score:
            second, score = score, rank
            best = (x, y, int(round((along-CENTER)*1000.0/L2)), d)
        elif rank > second:
            second = rank
    return best if score-second >= 8 else None    # 两个同等可信的候选时不猜测

def track(blobs, prev):
    candidate = detect(blobs, prev)
    if candidate is None:
        return None, None                         # 丢失立即撤销有效标志，不复用旧坐标
    if prev is None or (candidate[0]-prev[0])**2+(candidate[1]-prev[1])**2 > MAX_JUMP**2:
        return candidate, None                    # 首次捕获和大跳变都要等下一帧确认
    return candidate, candidate

def packet(seq, ball):
    x, y, err, diameter = ball if ball else (0, 0, 0, 0)
    buf = bytearray(12)                           # 小端序，定长串口帧
    buf[0], buf[1], buf[2], buf[3] = 0xA5, 0x5A, seq & 255, 1 if ball else 0
    for offset, number in ((4,x), (6,y), (8,err)):
        buf[offset], buf[offset+1] = number & 255, (number >> 8) & 255
    buf[10] = diameter
    check = 0
    for i in range(11):
        check ^= buf[i]                           # 异或校验，覆盖帧头至直径
    buf[11] = check
    return buf

def run():
    import sensor, time
    uart = None
    if SEND_UART:
        from pyb import UART
        uart = UART(3, 115200)                    # P4 发给 F103 的 PA10，P5 留空
        uart.init(115200, 8, None, 1)
    sensor.reset()
    sensor.set_pixformat(sensor.GRAYSCALE)        # 单通道灰度图
    sensor.set_framesize(sensor.QVGA)              # 320 × 240
    sensor.skip_frames(time=1800)                 # 留出曝光稳定时间
    sensor.set_auto_gain(False)
    sensor.set_auto_exposure(False)
    sensor.skip_frames(time=250)
    ref = None
    if EMPTY_REF:
        ref = sensor.alloc_extra_fb(320, 240, sensor.GRAYSCALE)
        ref.replace(sensor.snapshot())            # 仅保存一帧空槽到内存
        print("EMPTY REF OK - place ball now")
    threshold = [(DIFF_MIN,255)] if EMPTY_REF else [(0,DARK_MAX)]
    prev, seq = None, 0
    clock, last = time.clock(), time.ticks_ms()
    nx, ny = int(round(-DY*HALF_WIDTH/L)), int(round(DX*HALF_WIDTH/L))
    while True:
        clock.tick()
        img = sensor.snapshot()
        if EMPTY_REF:
            img.difference(ref)                   # 该模式下预览显示差分图
        blobs = img.find_blobs(threshold, roi=ROI, x_stride=1, y_stride=1,
                               pixels_threshold=max(6, MIN_D*MIN_D//5),
                               area_threshold=MIN_D*MIN_D, merge=False)
        prev, ball = track(blobs, prev)
        if uart is not None:
            uart.write(packet(seq, ball))         # 无球时仍发送无效帧，区别于断线
        seq = (seq+1) & 255
        label = "WAIT" if prev else "LOST"
        if ball:
            label = "X%d Y%d E%d D%d" % ball
        if OVERLAY:
            for sign in (-1, 1):
                img.draw_line((A[0]+sign*nx,A[1]+sign*ny,B[0]+sign*nx,B[1]+sign*ny), color=130)
            img.draw_cross(A[0], A[1], color=100, size=4)
            img.draw_cross(B[0], B[1], color=100, size=4)
            img.draw_cross(TARGET[0], TARGET[1], color=0 if not EMPTY_REF else 255, size=7)
            if prev:
                img.draw_circle(prev[0], prev[1], prev[3]//2+2, color=255 if EMPTY_REF else 0)
            img.draw_rectangle((0,0,246,14), color=0, fill=True)
            img.draw_string(2,2,label,color=255)
        now = time.ticks_ms()
        if PRINT_MS and time.ticks_diff(now,last) >= PRINT_MS:
            print(label, "fps=%.1f" % clock.fps())
            last = now

if __name__ == "__main__":
    run()
