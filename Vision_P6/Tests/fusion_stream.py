"""模拟相机生成 40 帧，供 fusion_receiver.c 的联调测试使用。"""
import sys
from fusion_test import Tracker, Scene, cam

tracker = Tracker()
with open(sys.argv[1],"wb") as stream:
    for i in range(40):
        xs = [233] if i<16 else ([] if i<20 else [90])
        ball,reason,c = tracker.locate(Scene(xs),20)
        stream.write(cam["packet"](250+i,ball))
