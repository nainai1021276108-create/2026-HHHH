/* 电脑端测试。仅链接 vision.c，使用模拟帧，无需接入电机。 */
#include "vision.h"
#include <assert.h>
#include <stdio.h>
#include <string.h>
static Vision v;
static Jog j;
static Parser parser;
static unsigned ms,seq;
static void reset_all(void) {
    memset(&v,0,sizeof v); memset(&j,0,sizeof j);
    memset(&parser,0,sizeof parser); ms=0; seq=0;
}
static void tick(unsigned key) {
    auto_tick(&j,key,&v,ms++);
    assert(j.count>=-AUTO_MAX && j.count<=AUTO_MAX);
}
static void sample(int e,unsigned d,unsigned key) {
    unsigned k, x=(unsigned)(162+e*274/1000);
    unsigned char f[12]={165,90,0};
    f[2]=(unsigned char)seq++;
    if(d) {
        f[3]=1; f[4]=x&255; f[5]=x>>8; f[6]=122;
        f[8]=e&255; f[9]=((unsigned)e>>8)&255; f[10]=d;
    }
    for(k=0;k<11;k++) f[11]^=f[k];
    for(k=0;k<12;k++) vision_byte(&parser,&v,f[k],ms);
    for(k=0;k<20;k++) tick(key);
}
static void hold(int e,int n,unsigned key) {
    while(n--) sample(e,10,key);
}
int main(void) {
    int sign,base,save,i,prev;
    for(sign=-1;sign<=1;sign+=2) {
        reset_all();
        hold(sign*474,10,0); hold(sign*474,10,PLUS);
        assert(!j.count);
        hold(sign*474,10,PLUS);
        base=-AUTO_SIGN*sign;
        assert(j.count==base*9);
        hold(sign*474,20,PLUS); assert(j.count==base*10);
        hold(sign*474,190,PLUS);
        assert(j.count==base*AUTO_MAX && !v.centered);
        sample(sign*450,10,PLUS); assert(!v.boost);
        for(i=425;i>=0;i-=25) sample(sign*i,10,PLUS);
        assert(!v.centered && v.target*base<0);
        hold(0,50,PLUS); assert(j.count==0 && v.centered);
        hold(-sign*25,50,PLUS); assert(j.count*base<0 && !v.centered);
        save=j.count; sample(0,0,PLUS); hold(sign*474,40,PLUS);
        assert(!v.active && !j.ready && j.count==save);
        hold(sign*474,10,0); hold(sign*474,30,PLUS);
        assert(j.count==base*9);
        sample(sign*474,3,PLUS); assert(!v.valid && !v.active);
        hold(0,8,0); hold(0,25,PLUS);
        assert(!j.count);
        hold(sign*474,20,PLUS);
        for(i=0;i<250;i++) tick(PLUS);
        assert(!v.active && !j.ready && vision_status(&v,ms)==NO_LINK);
        save=j.count; hold(0,50,PLUS); assert(j.count==save);
        hold(0,10,0); hold(0,25,PLUS); assert(!j.count);
        sample(sign*474,10,PLUS); save=j.count;
        hold(0,25,0); assert(!v.active && j.count==save);
        tick(MINUS); assert(j.state==LOCKED && !j.step);
        hold(0,40,PLUS); assert(j.count==save);
        printf("PASS side %d, boost/limit/brake/center/loss/rearm/timeout/release/lock\n",sign);
    }
    /* 简化的滚动模型仅做回归，不能代替实测。 */
    for(sign=-1;sign<=1;sign+=2) {
        double e=sign*240, speed=0;
        reset_all(); hold((int)e,10,0);
        prev=0;
        for(i=0;i<600;i++) {
            sample((int)(e+(e>0?.5:-.5)),10,PLUS);
            speed+=(AUTO_SIGN*j.count*32.0-1.3*speed)*0.020;
            e+=speed*0.020;
            if(v.centered) prev++;
        }
        printf("MODEL final E=%.2f center_frames=%d\n",e,prev);
        assert(e>=-10 && e<=10 && v.centered);
    }
    return 0;
}
