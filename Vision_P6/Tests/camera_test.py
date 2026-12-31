"""在电脑运行，模拟 OpenMV 的色块和串口，不访问实际硬件。"""
from pathlib import Path
from types import SimpleNamespace
import sys
import runpy

root = Path(__file__).resolve().parents[1]
source = (root/'00__ACTIVE__OpenMV/main.py').read_text('utf-8')
compile((root/'00__ACTIVE__OpenMV/00_preview.py').read_text('utf-8'),'preview','exec')
m = runpy.run_path(str(root/'00__ACTIVE__OpenMV/main.py'))
track, packet = m['track'], m['packet']

def ball(x, y, w=14, h=14):
    return SimpleNamespace(x=lambda:x-w//2,y=lambda:y-h//2,w=lambda:w,h=lambda:h,
                           pixels=lambda:int(w*h*.72))

prev = None
for x, expected in [(30,-482),(95,-245),(162,0),(225,230),(290,467)]:
    prev, first = track([ball(x,120)],None)
    prev, confirmed = track([ball(x,120)],prev)
    assert first is None and confirmed==(x,120,expected,14)
assert track([],prev)==(None,None)
assert track([ball(270,180),ball(190,120,30,7),ball(3,120)],None)==(None,None)
assert track([ball(90,120),ball(200,120)],None)==(None,None)
assert track([ball(90,120)],prev)[1] is None
assert track([ball(288,120),ball(180,120)],prev)[1][0]==288
g={'__name__':'test'}
exec(source.replace('(26, 122)','(160, 20)').replace('(300, 121)','(160, 220)').replace('(162, 120)','(160, 120)'),g)
p,_=g['track']([ball(160,170)],None)
assert g['track']([ball(160,170)],p)[1][2]==250
out=Path(sys.argv[1]) if len(sys.argv)>1 else Path('frames.bin')
frames=[packet(254,None), packet(255,(30,120,-500,14)),packet(0,(160,120,0,14))]
frames.extend(packet(i,(290,120,500,14)) for i in range(1,31))
frames.append(packet(31,None))
out.write_bytes(b''.join(frames))
print("PASS: detection geometry, clutter, ambiguity, loss, jump, reacquisition, vertical axis, UART fixtures")
