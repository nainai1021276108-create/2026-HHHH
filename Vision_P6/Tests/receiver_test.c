#include "vision.h"
#include <assert.h>
#include <stdio.h>
#include <string.h>
static Parser p;
static Vision v;
static Jog j;
static unsigned char data[34][12];

static void feed(int frame,unsigned now)
{
    int k;
    for (k=0;k<12;k++) vision_byte(&p,&v,data[frame][k],now);
}
int main(int argc,char **argv)
{
    int k, t, saved;
    FILE *f;
    assert(argc==2);
    f=fopen(argv[1],"rb"); assert(f);
    assert(fread(data,12,34,f)==34); fclose(f);
    assert(vision_status(&v,0)==NO_LINK);
    vision_byte(&p,&v,0xA5,0); feed(0,1);
    assert(vision_status(&v,1)==LOST);
    feed(1,31); assert(v.error==-500 && v.x==30);
    feed(2,61); assert(v.error==0 && v.seq==0);
    data[3][4]^=1;
    feed(3,91); assert(v.seq==0);                  // 坏校验不得提交
    data[3][4]^=1;
    for(k=0;k<7;k++) vision_byte(&p,&v,data[3][k],100);
    feed(4,121); assert(v.error==500 && v.x==290); // 截断后重新同步
    feed(4,160); assert(v.stamp==121);             // 重复序号不得续期
    assert(vision_status(&v,270)==FOUND && vision_status(&v,271)==NO_LINK);
    feed(5,0xfffffff0u); assert(vision_status(&v,16)==FOUND);
    memset(&v,0,sizeof v);
    for(t=0;t<750;++t) {
        if (!(t%30)) feed(3+t/30,(unsigned)t);
        auto_tick(&j,t<180 ? 0 : PLUS,&v,(unsigned)t);
        assert(j.count>=-AUTO_MAX && j.count<=AUTO_MAX);
        if(t<380) assert(!j.count);
    }
    assert(j.count==-8*AUTO_SIGN);                 // 正误差时按所设机械方向纠偏
    saved=j.count;
    feed(33,750);
    assert(vision_status(&v,750)==LOST && !v.target && !v.speed);
    for(t=750;t<1500;++t) {
        if(t>=780 && t%30==0) feed((t-780)/30,(unsigned)t);
        auto_tick(&j,PLUS,&v,(unsigned)t);
        assert(j.count==saved && !j.ready);        // 丢球后仍按住不能重启
    }
    auto_tick(&j,MINUS,&v,1500);
    assert(j.state==LOCKED && !j.step);
    printf("PASS: Python to C, CRC-free XOR, framing, timeout, PD, lock, sign=%d\n",AUTO_SIGN);
    return 0;
}
