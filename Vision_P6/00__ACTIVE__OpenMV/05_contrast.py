# Vision_P6 • 05 局部亮度差测试 • OpenMV H7 Plus • 仅供 IDE，绝不发送电机指令
# 先试空槽，再试原先容易丢球的右侧中段。中途不要重启脚本或改变照明。
A = (26, 122)                    # 左端标定点，沿用 04 的坐标
B = (300, 121)                   # 右端标定点。本方法只适合当前近水平的槽
TARGET = (162, 120)              # 保留实测目标，不用左右端点的平均值替代
MIN_C = 36                       # 局部亮度差起始门槛，需用实机空槽和有球的 C 验证
MAX_JUMP = 42                    # 相邻帧允许的最大横向位移，单位为像素
BLOCK = 100                      # 每隔多少帧输出一组统计

DX, DY = B[0]-A[0], B[1]-A[1]
L2 = DX*DX + DY*DY               # 和 main.py 一样，E 使用沿槽的千分偏差
if not (14 <= A[0] < TARGET[0] < B[0] <= 305 and abs(DY)*5 <= DX
        and min(A[1],B[1]) >= 4 and max(A[1],B[1]) <= 235):
    raise ValueError("Check horizontal track and 14px margins")
START, END = A[0]-14, B[0]+14    # 给两侧白槽参考区留足空间
ROWS = [A[1]+((x-A[0])*DY+DX//2)//DX for x in range(START, END+1)]
if min(ROWS) < 4 or max(ROWS) > 235:
    raise ValueError("Check sampling rows")
SUM = [0]*(len(ROWS)+1)          # 累加列亮度，避免对重叠区域反复读像素
SCORES = [0]*(DX+1)              # 每个可能球心对应一个亮度差

def locate(img):
    pixel = img.get_pixel
    total = 0
    for i in range(len(ROWS)):
        x, y = START+i, ROWS[i]  # 沿标定线每列取五点，减少钢球高光的影响
        total += pixel(x,y-4)+pixel(x,y-2)+pixel(x,y)+pixel(x,y+2)+pixel(x,y+4)
        SUM[i+1] = total
    peak, best = 0, 0
    for k in range(DX+1):
        i = k+14                 # i 为候选球心在采样带内的列号
        mid = (SUM[i+6]-SUM[i-5])//55       # 中央 11 列，每列 5 点
        left = (SUM[i-9]-SUM[i-14])//25     # 左侧相距 10～14 像素的白槽
        right = (SUM[i+15]-SUM[i+10])//25   # 右侧同样采样
        contrast = min(left,right)-mid      # 要求中心比两侧都暗，抑制单侧阴影边界
        SCORES[k] = contrast
        if contrast > peak:
            peak, best = contrast, k
    if peak < MIN_C:
        return None, peak, "LOW"             # 局部差不够，空槽一般显示这一项
    for k in range(DX+1):
        if abs(k-best) >= 15 and SCORES[k] >= max(MIN_C, peak-9):
            return None, peak, "TWO"         # 有两个相近的强峰时不猜
    i = best+14
    ref = min(SUM[i-9]-SUM[i-14], SUM[i+15]-SUM[i+10])//25
    wide = 0
    for j in range(i-5,i+6):
        if SUM[j+1]-SUM[j] <= 5*(ref-MIN_C//2):
            wide += 1
    if wide < 7:
        return None, peak, "THIN"            # 只有几列变暗，可能只是刻度或反光碎片
    x = A[0]+best
    y = ROWS[i]                               # 这是轴线高度，不是独立测得的球心 Y
    e = int(round(((x-TARGET[0])*DX+(y-TARGET[1])*DY)*1000.0/L2))
    return (x,e), peak, "OK"

def confirm(candidate, previous):
    if candidate is None:
        return None, None                     # 丢球立即清除，绝不沿用上一次 E
    if previous is None or abs(candidate[0]-previous[0]) > MAX_JUMP:
        return candidate, None                # 初次捕获或大跳变，等下一帧确认
    return candidate, candidate

def run():
    import sensor, time
    sensor.reset()
    sensor.set_pixformat(sensor.GRAYSCALE)    # 0 为黑，255 为白
    sensor.set_framesize(sensor.QVGA)         # 与原程序同为 320 × 240
    sensor.skip_frames(time=1800)
    sensor.set_auto_gain(False)               # 使用与 04 一致的锁定顺序
    sensor.set_auto_exposure(False)
    sensor.skip_frames(time=250)
    previous, batch = None, 0
    while True:
        batch += 1
        xs, es, cs = [], [], []
        wait = low = two = thin = 0
        start = time.ticks_ms()
        for frame in range(BLOCK):
            img = sensor.snapshot()
            candidate, c, reason = locate(img)
            cs.append(c)                      # 所有帧都统计 C，便于对比空槽
            previous, ball = confirm(candidate, previous)
            if ball is not None:
                x, e = ball
                xs.append(x)
                es.append(e)
                label = "X%d E%d" % (x,e)
                y = ROWS[x-START]
                img.draw_line((x,y-14,x,y-8),color=0)  # 两根短线只标横向位置
                img.draw_line((x,y+8,x,y+14),color=0)
            elif candidate is not None:
                wait += 1
                label = "WAIT"
            else:
                low += int(reason == "LOW")
                two += int(reason == "TWO")
                thin += int(reason == "THIN")
                label = "LOST " + reason
            img.draw_rectangle((0,0,320,30),color=0,fill=True)
            img.draw_string(2,2,"%s C%d USB ONLY" % (label,c),color=255)
            img.draw_string(2,16,"BLOCK %d  %d/%d" % (batch,frame+1,BLOCK),color=255)
        dt = max(1,time.ticks_diff(time.ticks_ms(),start))
        out = "B%d OK=%d/%d WAIT=%d LOST=%d" % (batch,len(es),BLOCK,wait,low+two+thin)
        if es:
            m = len(es)//2
            out += " X%d E%d E_RANGE=[%d,%d]" % (sorted(xs)[m],sorted(es)[m],min(es),max(es))
        else:
            out += " E=--"
        print(out+" C=[%d,%d] LOW=%d TWO=%d THIN=%d FPS=%.1f" %
              (min(cs),max(cs),low,two,thin,BLOCK*1000.0/dt))

if __name__ == "__main__":
    run()
