# OpenMV H7 Plus / F103ZET6，直接在 IDE 运行本文件。原钢球不需要涂色。
# 初次测试保持 PA5 关闭。只看画面时可拔下 P4 或把 SEND_UART 改为 False。
SEND_UART = True                # P4 → PA10，115200 8N1，共地
A, B = (26, 122), (300, 121)    # 左右端球心标定点，单位为 QVGA 像素
TARGET = (162, 120)             # 实物中心对应的像素
MIN_PERCENT = 13                # 中间至少比两侧较暗的背景暗 13%
MIN_DELTA = 10                  # 太暗时保留绝对门槛，防止放大噪声
MIN_BG = 40                     # 两侧参考亮度过低就暂停
MIN_D, MAX_D = 8, 20            # 可接受的边缘间距，单位像素
MAX_Y = 5                       # 球心最多偏离槽轴线多少像素
MAX_JUMP = 42                   # 单帧最大可信位移，超出要复核
MAX_AGE = 110                   # 预测最长有效间隔，毫秒
AUTO_EXPOSURE = True            # 环境光变化时让相机跟随曝光，增益仍锁定
USE_HOUGH = True                # 只复核边缘偏弱或形状可疑的单一候选
HOUGH_THRESHOLD = 1200          # 局部圆检测的投票门槛，需在实机上核对
BLOCK = 25                      # 每隔多少帧汇总一次

DX, DY = B[0]-A[0], B[1]-A[1]
L2 = DX*DX + DY*DY
if not (15 <= A[0] < TARGET[0] < B[0] <= 304 and abs(DY)*5 <= DX
        and 7 <= MIN_D <= MAX_D <= 20 and 0 <= MAX_Y <= 6
        and 1 <= MIN_PERCENT <= 90 and MIN_BG > 0 and BLOCK > 0):
    raise ValueError("Check A, B, TARGET, diameter and thresholds")
# 两端多采样 15 列，在有效行程边界仍能看到球外的白色水管。
START = A[0]-15
ROWS = [A[1]+((i-15)*DY+DX//2)//DX for i in range(DX+31)]
if min(ROWS)<21 or max(ROWS)>218 or abs(TARGET[1]-ROWS[TARGET[0]-START])>MAX_Y+1:
    raise ValueError("Check axis height and target")
COL = bytearray(len(ROWS))        # 每列五点平均灰度，亮度 0 至 255
SUM = [0]*(len(ROWS)+1)           # 前缀和，求局部平均值时不用重复读图

def scan(img):
    # 每个峰只保留最强的一列。同一帧最多精查四个区域，避免杂乱画面拖慢循环。
    pixel = img.get_pixel
    total = 0
    for i in range(len(ROWS)):
        x, y = START+i, ROWS[i]
        g = (pixel(x,y-4)+pixel(x,y-2)+pixel(x,y)+pixel(x,y+2)+pixel(x,y+4))//5
        COL[i] = g
        total += g
        SUM[i+1] = total
    peaks = []
    best = 0
    for i in range(15, DX+16):
        left = (SUM[i-10]-SUM[i-15])//5
        right = (SUM[i+16]-SUM[i+11])//5
        bg = min(left, right)                  # 防止把单侧阴影边界当成球
        if bg < MIN_BG:
            continue
        mid = (SUM[i+6]-SUM[i-5])//11
        delta = bg-mid
        if delta < MIN_DELTA:
            continue
        c = 100*delta//bg
        if c > best:
            best = c
        if c < MIN_PERCENT:
            continue
        if peaks and i-peaks[-1][1] <= 10:
            if c > peaks[-1][0]:
                peaks[-1] = (c,i,left,right,mid)
        else:
            peaks.append((c,i,left,right,mid))
    peaks.sort(reverse=True)
    return peaks, best

def geometry(img, peak):
    c,i,left,right,mid = peak
    # 从两侧向内找跨过半对比度的位置，避免把球心高光当成外边缘。
    l, r = i-11, i+11
    while l<i and 2*COL[l] > left+mid:
        l += 1
    while r>i and 2*COL[r] > right+mid:
        r -= 1
    w = r-l+1
    if not MIN_D <= w <= MAX_D or abs(l+r-2*i)>7:
        return None
    # 左边应由亮变暗，右边由暗变亮。跨四列求差，降低单像素噪声。
    edge = min(COL[l-2]-COL[l+2], COL[r+2]-COL[r-2])
    if edge < 4:
        return None
    center = (l+r+1)//2
    x, y = START+center, ROWS[center]
    if x < A[0]-2 or x > B[0]+2:
        return None
    bg = min(left,right)
    needed = max(MIN_DELTA//2, (bg-mid)//2)
    support = 0
    for j in range(center-5, center+6):
        if COL[j] <= bg-needed:
            support += 1
    if support < 7:                            # 与 F103 的 MIN_SUPPORT 一致
        return None
    # 沿纵向检查上下亮度是否恢复，长刻度、整条阴影不应通过。
    pixel = img.get_pixel
    top, bottom = 13, -13
    for dy in range(-11,12):
        row = y+dy
        value = (pixel(x-3,row)+pixel(x-2,row)+pixel(x,row)
                 +pixel(x+2,row)+pixel(x+3,row))//5
        if value <= bg-needed:
            if dy < top:
                top = dy
            bottom = dy
    h = bottom-top+1
    if h < MIN_D-2 or h > MAX_D+1 or abs(top+bottom)>2*MAX_Y:
        return None
    if 2*min(w,h)<max(w,h):
        return None
    y += (top+bottom)//2
    weak = edge*100 < 8*bg or 10*min(w,h)<6*max(w,h) or c<MIN_PERCENT+2
    return (x,y,w,support,c,weak)

def verify_circle(img, item):
    # 每帧最多调用一次，不在整幅画面找圆。固件无此功能时拒绝可疑目标。
    x,y,w = item[:3]
    if not USE_HOUGH or not hasattr(img,"find_circles"):
        return False
    if x<15 or x>304 or y<15 or y>224:
        return False
    radius = 15
    try:
        circles = img.find_circles(roi=(x-radius,y-radius,31,31),
                    x_stride=1,y_stride=1,threshold=HOUGH_THRESHOLD,
                    r_min=4,r_max=11,r_step=1)
    except (MemoryError, ValueError, TypeError, RuntimeError, OSError):
        return False
    for circle in circles:
        if (abs(circle.x()-x)<=3 and abs(circle.y()-y)<=3
                and 4<=circle.r()<=10 and abs(2*circle.r()-w)<=4):
            return True
    return False

class Tracker:
    def __init__(self):
        self.last = None
        self.velocity = 0                       # 横向像素每秒，有符号
        self.ready = False

    def lost(self, reason, c):
        self.last = None                        # 丢球立即清空，绝不用预测值发包
        self.velocity = 0
        self.ready = False
        return None,reason,c

    def locate(self, img, dt):
        if dt<=0 or dt>MAX_AGE:
            self.lost("STALE",0)
        peaks, best = scan(img)
        if len(peaks)>4:
            return self.lost("TWO",best)       # 过多干扰时不能只比较前几个
        options = []
        for peak in peaks[:4]:
            obj = geometry(img,peak)
            if obj is not None:
                options.append(obj)
        if not options:
            return self.lost("SHAPE" if peaks else "LOW",best)
        item = options[0]
        expected = None
        if self.last is not None:
            expected = self.last+max(-MAX_JUMP,min(MAX_JUMP,round(self.velocity*dt/1000)))
        if len(options)>1:
            if not self.ready:
                return self.lost("TWO",best)
            # 多目标时只接受预测窗口里的唯一实测目标，不能凭最高亮度差猜测。
            near = [o for o in options if abs(o[0]-expected)<=10]
            if len(near)!=1:
                return self.lost("TWO",best)
            item = near[0]
        x,y,w,support,c,weak = item
        if weak and not verify_circle(img,item):
            return self.lost("CIRCLE",c)
        previous = self.last
        self.last = x
        if (previous is None or abs(x-previous)>MAX_JUMP
                or (self.ready and abs(x-expected)>24)):
            self.velocity = 0
            self.ready = False                  # 第一次看到球或发生跳变，等下一帧确认
            return None,"WAIT",c
        speed = (x-previous)*1000//dt
        self.velocity = (self.velocity+speed)//2 if self.ready else speed
        self.ready = True
        e = int(round(((x-TARGET[0])*DX+(y-TARGET[1])*DY)*1000.0/L2))
        return (x,y,e,support),"HOUGH" if weak else "OK",c

def packet(seq, ball):
    x, y, err, width = ball if ball else (0, 0, 0, 0)
    buf = bytearray(12)                           # 小端序，定长串口帧
    buf[0], buf[1], buf[2], buf[3] = 0xA5, 0x5A, seq & 255, 1 if ball else 0
    for offset, number in ((4,x), (6,y), (8,err)):
        buf[offset], buf[offset+1] = number & 255, (number >> 8) & 255
    buf[10] = width
    check = 0
    for i in range(11):
        check ^= buf[i]                           # 异或校验，覆盖帧头至暗列数
    buf[11] = check
    return buf

def run():
    import sensor, time
    uart = None
    if SEND_UART:
        from pyb import UART
        uart = UART(3,115200)
        uart.init(115200,8,None,1)
    sensor.reset()
    sensor.set_pixformat(sensor.GRAYSCALE)
    sensor.set_framesize(sensor.QVGA)
    sensor.skip_frames(time=1800)
    sensor.set_auto_gain(False)
    sensor.set_auto_exposure(AUTO_EXPOSURE)
    sensor.skip_frames(time=250)
    tracker = Tracker()
    seq, last = 0, time.ticks_ms()
    while True:
        start = time.ticks_ms()
        counts = {"OK":0,"HOUGH":0,"WAIT":0,"LOW":0,"SHAPE":0,"TWO":0,"CIRCLE":0,"STALE":0}
        gap = 0
        for frame in range(BLOCK):
            img = sensor.snapshot()
            now = time.ticks_ms()
            dt = time.ticks_diff(now,last)       # 使用真实帧间隔，兼容计时器回绕
            last = now
            gap = max(gap,dt)
            ball,reason,c = tracker.locate(img,dt)
            if time.ticks_diff(time.ticks_ms(),now)>MAX_AGE:
                ball,reason,c = tracker.lost("STALE",c)
            if uart is not None:
                uart.write(packet(seq,ball))     # 无效帧仍发包，让主控立即待机
                seq = (seq+1)&255
            counts[reason] += 1
            label = reason
            if ball is not None:
                x,y,e,support = ball
                label = "%s X%d Y%d E%d W%d" % (reason,x,y,e,support)
                img.draw_cross(x,y,color=0,size=4)
            img.draw_rectangle((0,0,320,30),color=0,fill=True)
            img.draw_string(2,2,label,color=255)
            img.draw_string(2,16,"C%d%% %s dt%dms" % (c,"TX" if uart is not None else "USB",dt),color=255)
        elapsed = max(1,time.ticks_diff(time.ticks_ms(),start))
        print("GOOD=%d/%d H=%d WAIT=%d LOW=%d SHAPE=%d TWO=%d CIRCLE=%d STALE=%d GAP=%dms FPS=%.1f" %
              (counts["OK"]+counts["HOUGH"],BLOCK,counts["HOUGH"],counts["WAIT"],
               counts["LOW"],counts["SHAPE"],counts["TWO"],counts["CIRCLE"],
               counts["STALE"],gap,BLOCK*1000.0/elapsed))

if __name__ == "__main__":
    run()
