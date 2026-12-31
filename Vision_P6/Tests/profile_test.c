/* 只在电脑上测试，模拟每帧 20 ms 和 SysTick 的 1 ms 周期，不连接电机。 */
#include <stdio.h>
#include <string.h>
#include <assert.h>
#include "vision.h"
static Vision v;
static Jog j;
static Parser parser;
static unsigned ms,seq;
static void reset_all(void) {
    memset(&v,0,sizeof v); memset(&j,0,sizeof j);
    memset(&parser,0,sizeof parser); ms=0; seq=0;
}
static void ticks(unsigned key,unsigned n) {
    while(n--) {
        int before=j.count;
        auto_tick(&j,key,&v,ms++);
        assert(j.count>=-AUTO_MAX && j.count<=AUTO_MAX);
        if (j.count!=before) {
            assert(v.enabled && v.active && v.good>=RESUME_FRAMES);
            assert(j.step && j.state==HOLD);
        }
    }
}
static void send_frame(int e,unsigned width) {
    unsigned k, x=(unsigned)(162+e*274/1000);
    unsigned char f[12]={165,90,0};
    f[2]=(unsigned char)seq++;
    if(width) {
        f[3]=1; f[4]=x&255; f[5]=x>>8; f[6]=122;
        f[8]=e&255; f[9]=((unsigned)e>>8)&255; f[10]=width;
    }
    for(k=0;k<11;k++) f[11]^=f[k];
    for(k=0;k<12;k++) vision_byte(&parser,&v,f[k],ms);
}
static void hold(int e,int n,unsigned key) {
    while(n--) { send_frame(e,10); ticks(key,20); }
}
static void tap(void) {
    ticks(0,30); ticks(PLUS,35); ticks(0,35);
}
// 单独向控制器提供已滤波的球位和速度，观察同一位置下的制动滞回。
static void sample(int e, int speed) {
    v.stamp=ms; v.seen=v.valid=1; v.good=10;
    v.pos_q=e*16; v.error=e; v.speed=speed;
    ticks(0,20);
}
static void check_profile(int sign) {
    int i,slow_goal;
    reset_all(); tap();
    for(i=0;i<30;i++) sample(sign*200,-sign*100);
    assert(v.ref==-sign*REF_MAX && !v.braking);
    slow_goal=sign*v.target;
    sample(sign*200,-sign*440);                 // 高于进入门槛
    assert(v.braking && !v.ref && sign*v.target<slow_goal);
    sample(sign*200,-sign*380);                 // 两门槛之间保持制动
    assert(v.braking);
    sample(sign*200,-sign*300);
    assert(!v.braking && sign*v.ref==-16);     // 退出制动后逐渐恢复
    sample(sign*200,-sign*380);
    assert(!v.braking);
    sample(sign*200,sign*600);                  // 向外滚不进入制动
    assert(!v.braking && sign*v.target>0);
    sample(-sign*200,sign*50);
    assert(v.ref*sign>=0 && v.ref*sign<=16);    // 换边重新规划
    reset_all(); tap();
    for(i=0;i<20;i++) sample(sign*32,0);
    assert(v.ref*sign==-120);                   // sqrt(2*600*(32-20))
    reset_all(); tap(); hold(0,40,0);
    assert(v.centered);
    sample(sign*24,0); assert(v.centered && !v.target);
    sample(sign*30,0); assert(!v.centered);
    printf("PASS side %d: speed envelope, hysteresis, direction, center band\n",sign);
}
static void check_recovery(int sign) {
    int i,saved,old;
    for(i=0;i<6;i++) {
        reset_all(); tap();
        hold(sign*500,100,0);
        saved=j.count; old=v.boost;
        assert(saved*sign>45 && old*sign>30);
        send_frame(0,0); ticks(0,i==1 ? REJOIN_MS+1 : 40);
        assert(!v.active && v.pauses==1 && saved==j.count);
        if(i==4) { tap(); tap(); assert(v.enabled && !v.rejoin && !v.pauses); }
        if(i==2) hold(-sign*500,5,0);             // 换边
        else if(i==3) hold(sign*400,5,0);         // 同侧移远
        else if(i==5) {                           // 同侧仍在快速移动
            int k;
            for (k=0;k<5;k++) hold(sign*(500-7*k),1,0);
        }
        else hold(sign*500,5,0);
        assert(v.active && j.count==saved);
        if(!i) {
            assert(v.boost*sign>30 && v.boost*sign<=old*sign);
            hold(sign*500,8,0);
            assert(j.count*sign>=saved*sign);
            printf("PASS short loss side %d: held=%d, after 8 frames=%d\n",sign,saved,j.count);
        } else assert(!v.boost);
    }
}
static void check_timing(void) {
    int i,prev,at=-1,period=0,gaps=0;
    reset_all(); tap();
    j.state=HOLD; j.direction=1;
    v.seen=v.active=v.enabled=v.valid=1; v.good=10; v.used=v.stamp=ms;
    v.target=16;
    for(i=0;i<110;i++) {
        prev=j.count; ticks(0,1);
        if(j.count!=prev) {
            if(at>=0) assert(i-at==period);
            at=i; gaps++;
            period=(16-prev>=10)?4:((16-prev>=4)?6:8);
        }
    }
    assert(gaps==16);
    reset_all(); tap(); hold(450,20,0);
    assert(v.active); 
    for(i=0;i<12;i++) vision_byte(&parser,&v,i==0?165:(i==1?90:0),ms);
    ticks(0,1); assert(!v.active && !v.good);
    hold(450,5,0); assert(v.active);
    prev=j.count;
    for(i=0;i<10;i++) { seq--; hold(450,1,0); }
    assert(!v.active && vision_status(&v,ms)==STALE);
    ticks(0,100); assert(j.count==prev);
    puts("PASS STEP periods 4/6/8 ms, bad XOR and duplicate frames");
}
int main(void) {
    int i,sign,saved,last;
    setbuf(stdout,NULL);
    check_timing();
    for(sign=-1;sign<=1;sign+=2) {
        check_profile(sign); check_recovery(sign);
    }
    reset_all();
    hold(500,20,PLUS); hold(500,20,0);           // 按着 PA5 上电不能自启
    assert(!v.enabled && j.state==OFF && !j.count);
    ticks(PLUS,10); ticks(0,5); ticks(PLUS,18); ticks(0,40);
    assert(!v.enabled);
    hold(500,30,PLUS); hold(500,8,0);            // 长按只有一次开关动作
    assert(v.enabled && v.active && j.count>0);
    hold(500,10,PLUS); hold(500,30,0); assert(!v.enabled && !v.active);
    saved=j.count; hold(-500,30,0); assert(j.count==saved);
    puts("PASS boot, bounce, long press, second press");
    for (sign=-1;sign<=1;sign+=2) {
        reset_all(); ms=0xffffffc0u; seq=253;
        tap(); assert(v.enabled && !v.active && !j.count);
        hold(sign*500,4,0); assert(!v.active && j.state==OFF);
        hold(sign*500,1,0); assert(v.active && j.state==HOLD);
        for (i=0;i<200 && j.count*sign<55;i++) hold(sign*500,1,0);
        assert(j.count==55*sign);
        printf("side %d: steady CMD %d ",sign,j.count);
        hold(sign*496,1,0); hold(sign*500,1,0);
        assert(j.count*sign>=54);
        for (i=1;i<=20;i++) {
            last=v.target*sign;
            hold(sign*(500-5*i),1,0);
            assert(v.target*sign>=last-1);
        }
        printf("at E=%d TGT=%d CMD=%d ",v.error,v.target,j.count);
        assert(v.boost*sign>=40 && j.count*sign>=48);
        hold(sign*400,20,0); assert(j.count*sign>=48);
        printf("stopped halfway CMD=%d\n",j.count);
        saved=j.count; send_frame(0,0); ticks(0,500);
        assert(v.enabled && !v.active && j.state==HOLD && !j.step && j.count==saved);
        hold(sign*400,4,0); assert(!v.active && j.count==saved);
        hold(sign*400,1,0); assert(v.active && j.count==saved);
        hold(0,55,0); assert(v.centered && v.active && !j.count);
        hold(-sign*400,12,0); assert(j.count*sign<0 && !v.centered);
        send_frame(450,3); ticks(0,20); assert(!v.active && v.enabled);
        hold(450,6,0); assert(v.active);
        seq++; hold(450,1,0); assert(!v.active);
        hold(450,4,0); assert(v.active);
        ticks(0,FRAME_MAX_MS-20+1); assert(!v.active && vision_status(&v,ms)==STALE);
        saved=j.count; ticks(0,LINK_TIMEOUT); assert(j.count==saved && vision_status(&v,ms)==NO_LINK);
        hold(0,5,0); assert(v.active);
        send_frame(0,0); ticks(0,30); tap();      // 等球时关掉，放回后不得启动
        saved=j.count; hold(500,40,0); assert(!v.enabled && !v.active && j.count==saved);
        tap(); hold(sign*500,8,0); assert(v.active);
        ticks(BOTH,1); assert(j.state==LOCKED && !j.step && !v.enabled);
        saved=j.count; tap(); hold(500,40,0); assert(j.state==LOCKED && j.count==saved);
    }
    puts("PASS no ball start, 5-frame reacquisition, weak/invalid/lost, stale, disconnect, button off, PC1 lock");
    reset_all(); tap(); hold(500,9000,0); assert(j.count==AUTO_MAX);
    saved=j.count; send_frame(0,0); ticks(0,100); assert(j.count==saved);
    reset_all(); tap(); hold(-500,9000,0); assert(j.count==-AUTO_MAX);
    puts("PASS +/-3200 limit");
    /* 简化模型只测试偏移后能否持续纠偏。实际每脉冲的加速度和摩擦仍需实测。 */
    for (last=120; last<=480; last+=120) for (sign=-1; sign<=1; sign+=2) {
        double e=sign*last, speed=0.0;
        reset_all(); tap();
        for (i=0;i<900;i++) {
            int x=(int)(162+e*0.274+0.5);
            int val=(x-162)*1000;
            hold((val+(val>0?137:-137))/274,1,0);
            speed+=(AUTO_SIGN*j.count*32.0-1.3*speed)*0.020;
            e+=speed*0.020;
        }
        printf("MODEL start=%d final E=%.2f CENTER=%u\n",sign*last,e,v.centered);
        assert(v.centered && v.enabled && !j.count);
    }
    return 0;
}
