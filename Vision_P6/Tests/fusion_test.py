"""仅使用标准库，电脑运行 python Vision_P6/Tests/fusion_test.py。"""
import runpy
from pathlib import Path
from types import SimpleNamespace
import sys

path = Path(__file__).resolve().parents[1]/"00__ACTIVE__OpenMV"/"00__ACTIVE__07_fusion.py"
cam = runpy.run_path(str(path))
Tracker = cam["Tracker"]

class Scene:
    # 用解析几何模拟反光钢球，不依赖 IDE 或相机。
    def __init__(self, xs=(), light=220, radius=7, depth=40, shine=False, shape="", circle=None):
        self.xs, self.light, self.radius = xs,light,radius
        self.depth,self.shine,self.shape = depth,shine,shape
        self.circle,self.calls = circle,0

    def get_pixel(self,x,y):
        assert 0<=x<320 and 0<=y<240
        bg = self.light
        if self.shape=="slope":
            bg -= x//5
        if self.shape=="shadow" and x<130:
            return bg//2
        if self.shape=="stripe" and 120<=x<=133:
            return bg//3
        for cx in self.xs:
            dx,dy = x-cx,y-122
            if dx*dx+dy*dy<=self.radius**2:
                if self.shine and dx*dx+dy*dy<6:
                    return min(255,bg+18)
                return bg*(100-self.depth)//100
        return bg

    def find_circles(self, **kw):
        self.calls+=1
        x,y,w,h=kw["roi"]
        assert 0<=x<=320-w and 0<=y<=240-h and w==h==31
        if self.circle is None:
            return []
        return [SimpleNamespace(x=lambda:self.circle,y=lambda:122,r=lambda:7)]

def twice(scene):
    t=Tracker()
    assert t.locate(scene,20)[0] is None
    return t.locate(scene,20)

def check():
    for shape in ("","stripe","shadow","slope"):
        assert twice(Scene(shape=shape))[0] is None
    for radius in (2,3,13,17):
        assert twice(Scene([162],radius=radius))[0] is None
    assert twice(Scene([162],light=28))[0] is None
    assert twice(Scene([162],depth=8))[0] is None
    for x in (26,90,162,233,300):
        for light in (65,110,170,240):
            for shine in (False,True):
                s=Scene([x],light=light,shine=shine)
                ball,reason,c=twice(s)
                assert ball is not None and abs(ball[0]-x)<=1,(x,light,shine,reason,c)
                assert ball[3]>=7 and s.calls==0
                if x==162:
                    assert ball[2]==0
                else:
                    assert (x-162)*ball[2]>0
    assert twice(Scene([224],shape="slope"))[0] is not None
    print("PASS empty, stripe, shadow, gradient, size, dark and 40 position/light/glare cases")
    # 对霍夫分支提供假返回值，真机才有 OpenMV 的圆投票运算。
    s=Scene([162],depth=14,circle=162)
    assert twice(s)[1]=="HOUGH" and s.calls==2
    for x in (None,170):
        assert twice(Scene([162],depth=14,circle=x))[0] is None
    assert twice(Scene([90,180]))[1]=="TWO"
    t=Tracker()
    assert t.locate(Scene([110]),20)[1]=="WAIT"
    assert t.locate(Scene([115]),20)[0][0]==115
    assert t.locate(Scene([120,230]),20)[0][0]==120
    assert t.locate(Scene(),20)[0] is None
    assert t.locate(Scene([120,230]),20)[0] is None
    assert t.locate(Scene([125]),20)[1]=="WAIT"
    assert t.locate(Scene([130]),20)[0][0]==130
    assert t.locate(Scene([260]),20)[1]=="WAIT"
    assert t.locate(Scene([260]),20)[0][0]==260
    assert t.locate(Scene([260]),150)[1]=="WAIT"
    for ball in (None,(27,121,-493,10),(299,122,500,11)):
        b=cam["packet"](257,ball)
        assert len(b)==12 and b[:4]==bytes([165,90,1,int(bool(ball))])
        xor=0
        for a in b:
            xor^=a
        assert not xor
        assert int.from_bytes(b[8:10],"little",signed=True)==(ball[2] if ball else 0)
        if not ball:
            assert not any(b[4:11])
    print("PASS mock Hough gate, prediction, ambiguity, lost, reacquire, jump, time gap, UART")

def loop():
    class End(Exception):
        pass
    class Camera(Scene):
        def draw_rectangle(self,*a,**kw): pass
        draw_cross=draw_string=draw_rectangle
    count,packets=[0],[]
    def snapshot():
        count[0]+=1
        if count[0]>27:
            raise End
        return Camera([162] if count[0]<=24 else [])
    def noop(*a,**kw): pass
    mocks=dict(sensor=SimpleNamespace(reset=noop,GRAYSCALE=1,QVGA=2,set_framesize=noop,
                 set_pixformat=noop,set_auto_gain=noop,set_auto_exposure=noop,
                 skip_frames=noop,snapshot=snapshot),
               pyb=SimpleNamespace(UART=lambda *a:SimpleNamespace(init=noop,write=packets.append)),
               time=SimpleNamespace(ticks_ms=lambda:count[0]*20,ticks_diff=lambda a,b:a-b))
    old={key:sys.modules.get(key) for key in mocks}
    try:
        sys.modules.update(mocks)
        cam["run"]()
    except End:
        pass
    finally:
        for key,val in old.items():
            if val is None:
                sys.modules.pop(key,None)
            else:
                sys.modules[key]=val
    assert [b[3] for b in packets]==[0]+[1]*23+[0]*3
    assert [b[2] for b in packets]==list(range(27))
    print("PASS camera loop with simulated 20 ms clock and UART")

if __name__=="__main__":
    check()
    loop()
