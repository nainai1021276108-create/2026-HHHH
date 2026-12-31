"""主循环接口冒烟测试。使用假的帧、时钟和串口，不访问摄像头。"""
from pathlib import Path
import sys
from types import SimpleNamespace as NS

folder=Path(__file__).resolve().parents[1]/'00__ACTIVE__OpenMV'
source=(folder/'main.py').read_text('utf8')
class End(Exception):
    pass
def ignore(*a,**kw):
    pass
def snapshot():
    global period
    period+=1
    if period>18: raise End()
    return img
def find(threshold,**kw):
    assert kw['roi'][2]>0 and kw['roi'][3]>0
    assert threshold==([(20,255)] if ref else [(0,180)])
    return [] if period>=15 else [NS(x=lambda:155,y=lambda:113,w=lambda:14,h=lambda:14,pixels=lambda:145)]
img=NS(draw_line=ignore,draw_cross=ignore,draw_rectangle=ignore,draw_circle=ignore,
       draw_string=ignore,find_blobs=find,difference=ignore,replace=ignore)
sys.modules['sensor']=NS(reset=ignore,set_pixformat=ignore,set_framesize=ignore,skip_frames=ignore,
    set_auto_gain=ignore,set_auto_exposure=ignore,alloc_extra_fb=lambda *a:img,snapshot=snapshot,
    QVGA=1,GRAYSCALE=2,RGB565=3)
sys.modules['pyb']=NS(UART=lambda *a:NS(init=ignore,write=sent.append))
sys.modules['time']=NS(clock=lambda:NS(tick=ignore,fps=lambda:30),ticks_ms=lambda:period*33,ticks_diff=lambda a,b:a-b)
for case in ('preview','light','diff','usb'):
    period=0
    ref=case=='diff'
    sent=[]
    program=(folder/'00_preview.py').read_text('utf8') if case=='preview' else source
    if ref: program=program.replace('EMPTY_REF = False','EMPTY_REF = True')
    if case=='usb': program=program.replace('SEND_UART = True','SEND_UART = False')
    try:
        exec(program,{'__name__':'__main__'})
        raise AssertionError('loop terminated early')
    except End:
        pass
    if case in ('light','diff'):
        assert len(sent)==18-int(ref)
        assert not sent[0][3] and sent[1][3] and not sent[-1][3]
        assert sent[1][4:10]==bytes([162,0,120,0,0,0])
    else:
        assert not sent
    print('PASS:',case)
