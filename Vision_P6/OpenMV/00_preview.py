# 第一步，只接 Micro USB。用 OpenMV IDE 打开后，点左下角插头和绿色三角。
# 此脚本在内存中运行，不写入相机，不控制电机。按红色停止按钮退出。
import sensor, time

sensor.reset()                             # 初始化镜头
sensor.set_pixformat(sensor.RGB565)         # 彩色预览，便于判断照明和钢球反光
sensor.set_framesize(sensor.QVGA)           # 与识别程序保持相同的 320 × 240 坐标
sensor.skip_frames(time=1500)              # 等待自动曝光稳定
clock = time.clock()                       # 统计采集帧率
n = 0
while True:
    clock.tick()
    img = sensor.snapshot()                 # 右侧帧缓冲区自动显示，保留原图供截图
    n += 1
    if n % 15 == 0:
        print("PREVIEW 320x240  FPS=%.1f" % clock.fps())  # 串行终端显示帧率
