# Vision_P6 / F103ZET6。仅用于 OpenMV IDE 对比，不初始化串口，不写相机，不控制电机。
# 以 12 月 30 日的 main.py 几何和筛选条件为准。改变标定后，请同步下面的几何参数。
# 空槽、左端、中点、右端分别保持静止，每次移动后略过跨位置的批次。
LEVELS = (160, 170, 180)        # 同一张灰度图分别检测，画标记之前完成全部检测
BLOCK = 100                     # 每 100 帧汇总一次。第一帧确认也按 WAIT 统计
A = (26, 122)                 # 钢球在负端标记处时的球心像素 (x, y)
B = (300, 121)                # 钢球在正端标记处时的球心像素，竖槽也可用
TARGET = (162, 120)           # 要保持的球心位置，放球实测，不要求是图像中心
HALF_WIDTH = 9               # 允许球心偏离槽轴线的最大距离，单位像素
MIN_D, MAX_D = 3, 18          # 球像直径范围，单位像素
MAX_JUMP = 42                 # 相邻两帧球心最大合理位移，跳变时先重新确认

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

def summary(level, hits, wait, lost):
    # X/Y/E/D 分别取有效帧的中位数。区间为本批实际出现的最小和最大 E。
    s = "T%d OK=%d/%d WAIT=%d LOST=%d" % (level, len(hits), BLOCK, wait, lost)
    if not hits:
        return s + " E=--"
    def median(index):
        arr = sorted([b[index] for b in hits])
        k = len(arr)//2
        return (arr[k]+arr[(len(arr)-1)//2])*0.5
    es = [b[2] for b in hits]
    return s + " X=%.1f Y=%.1f E=%.1f E_RANGE=[%d,%d] D=%.1f" % (
        median(0), median(1), median(2), min(es), max(es), median(3))

def run():
    import sensor
    sensor.reset()
    sensor.set_pixformat(sensor.GRAYSCALE)
    sensor.set_framesize(sensor.QVGA)
    sensor.skip_frames(time=1800)
    sensor.set_auto_gain(False)
    sensor.set_auto_exposure(False)
    sensor.skip_frames(time=250)
    prev = [None for t in LEVELS]       # 三个阈值独立跟踪，不能串用上一帧的坐标
    batch = 0
    while True:
        batch += 1
        hits = [[] for t in LEVELS]
        wait, lost = [0]*len(LEVELS), [0]*len(LEVELS)
        for frame in range(BLOCK):
            img = sensor.snapshot()
            labels = []
            for i, level in enumerate(LEVELS):
                blobs = img.find_blobs([(0,level)], roi=ROI, x_stride=1, y_stride=1,
                                       pixels_threshold=max(6, MIN_D*MIN_D//5),
                                       area_threshold=MIN_D*MIN_D, merge=False)
                prev[i], ball = track(blobs, prev[i])
                if ball:
                    hits[i].append(ball)
                    status = "X%d Y%d E%d D%d" % ball
                elif prev[i]:
                    wait[i] += 1
                    status = "WAIT"
                else:
                    lost[i] += 1
                    status = "LOST"
                labels.append("T%d %s" % (level, status))
            # 保留槽内原画面，避免叠加的标记挡住反光和边缘。
            img.draw_rectangle((0,0,320,54), color=0, fill=True)
            for i, label in enumerate(labels):
                img.draw_string(2, 2+13*i, label, color=255)
            img.draw_string(2,41,"BLOCK %d    %d/%d    USB ONLY" % (batch,frame+1,BLOCK),color=255)
        print("---- BLOCK %d ----" % batch)
        for i, level in enumerate(LEVELS):
            print(summary(level,hits[i],wait[i],lost[i]))

if __name__ == "__main__":
    run()
