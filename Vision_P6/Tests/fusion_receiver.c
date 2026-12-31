/* 在电脑上把 00__ACTIVE__07_fusion.py 的二进制帧交给实际 F103 解码和控制逻辑。 */
#include <assert.h>
#include <stdio.h>
#include "vision.h"

int main(int argc, char **argv) {
    Vision v = {0};
    Jog j = {0};
    Parser p = {{0},0};
    unsigned now=0, i, k;
    int saved=0;
    FILE *fp;
    assert(argc==2);
    fp=fopen(argv[1],"rb");
    assert(fp);
    while(now<100) {
        auto_tick(&j,now>=30 && now<65 ? PLUS : 0,&v,now);
        ++now;
    }
    assert(v.enabled && !v.active);
    for(i=0;i<40;i++) {
        unsigned char buf[12];
        assert(fread(buf,1,12,fp)==12);
        for(k=0;k<12;k++) vision_byte(&p,&v,buf[k],now);
        assert(v.seq==((250+i)&255));
        for(k=0;k<20;k++) auto_tick(&j,0,&v,now++);
        if(i==0 || (i>=16 && i<=20)) assert(!v.valid && !v.active);
        if(i==15) {
            assert(v.active && v.error>245 && v.error<275 && j.count>0);
            saved=j.count;
        }
        if(i>=16 && i<=24) assert(!v.active && j.count==saved);
        if(i==25) assert(v.active && v.error<0 && v.good==5);
    }
    assert(v.error<-245 && v.error>-275 && j.count<0 && v.pauses==1);
    fclose(fp);
    puts("PASS OpenMV -> F103 packet decoding, wrap, pause, five-frame resume, opposite side");
    return 0;
}
