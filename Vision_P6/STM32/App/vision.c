#include "vision.h"

static int clip(int x, int limit)              // 对称限幅，防止过大的目标值
{
    return x > limit ? limit : (x < -limit ? -limit : x);
}

int vision_status(const Vision *v, uint32_t now)
{
    if (!v->seen || now-v->stamp >= LINK_TIMEOUT) return NO_LINK;
    return v->valid ? FOUND : LOST;             // 有无效帧代表通信正常，但尚未找到球
}

static int decode(Vision *v, const uint8_t *b, uint32_t now)
{
    unsigned i, sum = 0;
    int x = b[4] + 256*b[5], y = b[6] + 256*b[7];
    int e = b[8] + 256*b[9];                   // 用有符号整数还原小端误差
    uint32_t dt = now - v->stamp;              // 无符号差兼容毫秒计数器回绕
    int consecutive = vision_status(v, now)==FOUND && ((v->seq+1u)&255u)==b[2];
    for (i=0; i<12; ++i) sum ^= b[i];          // 包括末字节的异或结果须为零
    if (e >= 32768) e -= 65536;
    if (sum || b[3]>1 || x>=320 || y>=240 || e < -1000 || e>1000) return 0;
    if (b[3] ? !b[10] : (x || y || e || b[10])) return 0;
    if (v->seen && dt<LINK_TIMEOUT && v->seq==b[2]) return 1; // 重复帧不续期
    if (consecutive && b[3] && dt) {
        int instant = clip((e-v->error)*1000/(int)dt, 3000);
        v->speed = (3*v->speed+instant)/4;      // 只在新帧到来时更新速度，减小微分噪声
        if (v->good<100) ++v->good;
    } else {
        v->speed = 0;                          // 丢帧或刚恢复时重置微分项
        v->good = b[3];
    }
    v->seq=b[2]; v->stamp=now; v->seen=1;
    v->valid=b[3]; v->x=x; v->y=y; v->error=e;
    if (e>=-DEADBAND && e<=DEADBAND) e=0;      // 只对比例项设置中心死区
    v->target = clip(-AUTO_SIGN*(KP*e + KD*v->speed)/1000, AUTO_MAX);
    v->target = clip(v->target, JOG_LIMIT_PULSES);
    return 1;
}

int vision_byte(Parser *p, Vision *v, uint8_t byte, uint32_t now)
{
    unsigned i;
    if (!p->n && byte!=0xA5) return 0;         // 丢弃帧头前的噪声
    if (p->n==1 && byte!=0x5A) {
        p->n = byte==0xA5 ? 1u : 0u;          // A5 A5 5A 保留后一个 A5
        return 0;
    }
    p->buf[p->n++]=byte;
    if (p->n<12) return 0;
    if (decode(v,p->buf,now)) { p->n=0; return 1; }
    for (i=1; i<12; ++i) {                     // 错位后保留下一帧已经到达的前缀
        if (p->buf[i]==0xA5 && (i==11 || p->buf[i+1]==0x5A)) break;
    }
    p->n=12-i;
    if (p->n) {
        unsigned k;
        for (k=0; k<p->n; ++k) p->buf[k]=p->buf[k+i];
    }
    return 0;
}

// 自动模式专用。启动前人工置水平。松手或丢球停止追加脉冲，保持力仍存在。
void auto_tick(Jog *j, unsigned keys, const Vision *v, uint32_t now)
{
    int dir;
    if (keys & MINUS || j->state==LOCKED) {    // PC1 禁用并锁定，需支撑机构后复位
        j->state=LOCKED; j->step=0; j->ready=0; return;
    }
    if (j->delay) {                            // 保证 STEP 高低各 5 ms
        --j->delay;
        if (!j->delay && j->step) { j->step=0; j->delay=5; }
    }
    if (!keys || vision_status(v,now)!=FOUND || v->good<5 || !AUTO_SIGN) {
        j->stable=0;                           // 丢球后即使恢复也不能在按住时重启
        j->ready=!keys && vision_status(v,now)==FOUND && v->good>=5;
        return;
    }
    if (!j->ready) return;                     // 收到连续有效帧后须先放开 PA5
    if (j->stable<200) { ++j->stable; return; }// 按住 200 ms 才使能
    if (j->state==OFF) { j->state=HOLD; j->delay=10; return; }
    if (j->delay || v->target==j->count) return;
    dir = v->target>j->count;                  // 实时追踪有限目标，不累计旧误差
    if (j->direction!=dir) { j->direction=dir; j->delay=2; return; }
    if ((dir && j->count>=JOG_LIMIT_PULSES) || (!dir && j->count<=-JOG_LIMIT_PULSES)) return;
    j->step=1; j->delay=5;                     // 一个上升沿只走一个微步
    j->count+=dir ? 1 : -1;
}
