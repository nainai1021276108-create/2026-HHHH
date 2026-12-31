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
    v->support=b[10];
    if (consecutive && b[3] && b[10]>=MIN_SUPPORT && dt) {
        int instant = clip((e-v->error)*1000/(int)dt, 3000);
        v->speed = (3*v->speed+instant)/4;      // 只在新帧到来时更新速度，减小微分噪声
        if (v->good<100) ++v->good;
    } else {
        v->speed = 0;                          // 丢帧或刚恢复时重置微分项
        v->good = b[3] && b[10]>=MIN_SUPPORT;
    }
    v->seq=b[2]; v->stamp=now; v->seen=1;
    v->valid=b[3] && b[10]>=MIN_SUPPORT; v->x=x; v->y=y; v->error=e;
    // 接收只更新测量值。控制器在 PA5 已使能后对每个新帧计算一次。
    if (!v->valid) v->target=0;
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

static void pause_center(Vision *v)
{
    v->active=v->centered=v->watching=v->settling=0;
    v->anchor=0; v->confirming=v->unwinding=0;
    v->boost=0; v->target=0;                   // 仅清除内部量，暂停期间不发回零脉冲
}

// 观察球位变化。PD 仍逐帧计算，额外倾角单独处理，速度噪声不能把补偿一次清空。
static void update_trim(Vision *v, int e, int slow, int count, int pd, int limit)
{
    int delta = e-v->anchor;
    int toward = e>0 ? -delta : delta;          // 正数表示已向中心移动
    uint32_t now=v->stamp;
    if (!e || !v->anchor || ((e<0)!=(v->anchor<0))) {
        v->boost=0; v->anchor=e; v->since=now;
        v->confirming=v->unwinding=0;          // 已到中心、首次使能或跨侧，不能沿用原方向补偿
        v->watching=(e && slow);
        return;
    }
    if (v->boost>=-1 && v->boost<=1 &&
        (!slow || !v->watching || toward>STILL_E || toward < -STILL_E)) {
        // 只余一步时直接撤掉，保持近中心微调响应。
        v->boost=0;
        v->anchor=e; v->since=now; v->watching=slow;
        v->confirming=v->unwinding=0;
        return;
    }
    if (toward>STILL_E) {
        if (!v->confirming) {                  // 第一次离开原位置，仅记录时间
            v->confirming=1; v->moved_at=now;
        } else if (now-v->moved_at>=MOVE_MS) {
            if (!v->unwinding) v->unwind_at=now;
            v->unwinding=1; v->confirming=0;   // 连续向中心偏移才开始逐步减小倾角
            v->anchor=e; v->last_move=now;
        }
    } else {
        v->confirming=0;                       // 只跳一帧就回原位置，不撤补偿
        if (toward < -STILL_E) {               // 往端部走，暂停退补偿
            v->anchor=e; v->unwinding=0; v->since=now;
        }
    }
    if (v->unwinding) {
        if (!v->boost || (slow && !v->confirming && now-v->last_move>=STOP_MS)) {
            v->unwinding=0;                    // 球再次停住，保留余量并重新计时
            v->since=now;
        } else {
            int steps=(int)((now-v->unwind_at)/UNWIND_MS);
            if (steps>0) {
                v->boost-=clip(v->boost,steps); // 每隔 UNWIND_MS 撤一脉冲，不越过零
                v->unwind_at+=steps*UNWIND_MS;
            }
        }
    }
    v->watching=slow && !v->confirming && !v->unwinding;
    if (!v->watching || count!=v->target) {
        v->since=now;                          // 运动、观察、追目标期间都不再加力
    } else if (now-v->since>=STILL_MS) {
        if (pd+v->boost<limit && pd+v->boost> -limit)
            v->boost+=(e>0 ? 1 : -1);          // 原有低速补偿与单侧限位
        v->since=now;
    }
}

static void center_frame(Vision *v, int count)
{
    int e=v->error, speed=v->speed, pd, target;
    int inside=(e>=-DEADBAND && e<=DEADBAND);
    int slow=(speed>=-SLOW_E && speed<=SLOW_E);
    int limit=AUTO_MAX<JOG_LIMIT_PULSES ? AUTO_MAX : JOG_LIMIT_PULSES;
    if (v->active && v->used==v->stamp) return; // 同一帧不能多次加力
    v->used=v->stamp; v->active=1;

    if (inside && slow) {
        if (!v->settling) { v->near_since=v->stamp; v->settling=1; }
        v->centered=(v->stamp-v->near_since>=CENTER_MS);
    } else {
        v->settling=0; v->centered=0;           // 高速穿过中心时仍要减速
    }
    if (inside) e=0;
    if (slow) speed=0;
    pd=KP*e + KD*speed;                        // 回滚越快，越早回平或反向制动
    pd=(pd>=0 ? pd+500 : pd-500)/1000;         // 正负对称四舍五入
    if (!pd && e && slow) pd=e>0 ? 1 : -1;     // 消除整数除法造成的额外死区

    update_trim(v,e,slow,count,pd,limit);
    target=-AUTO_SIGN*(pd+v->boost);
    v->target=clip(target,limit);              // 限制相对开机水平零位的绝对位置
}

// 自动模式专用。启动前人工置水平。松手或丢球停止追加脉冲，保持力仍存在。
void auto_tick(Jog *j, unsigned keys, Vision *v, uint32_t now)
{
    int dir;
    if (keys & MINUS || j->state==LOCKED) {    // PC1 禁用并锁定，需支撑机构后复位
        pause_center(v);
        j->state=LOCKED; j->step=0; j->ready=0; return;
    }
    if (j->delay) {                            // 保证 STEP 高低各 2 ms
        --j->delay;
        if (!j->delay && j->step) { j->step=0; j->delay=2; }
    }
    if (!keys || vision_status(v,now)!=FOUND || v->good<5 || !AUTO_SIGN) {
        pause_center(v);
        j->stable=0;                           // 丢球后即使恢复也不能在按住时重启
        j->ready=!keys && vision_status(v,now)==FOUND && v->good>=5;
        return;
    }
    if (!j->ready) return;                     // 收到连续有效帧后须先放开 PA5
    if (j->stable<200) { ++j->stable; return; }// 按住 200 ms 才使能
    if (j->state==OFF) { j->state=HOLD; j->delay=10; return; }
    center_frame(v,j->count);
    if (j->delay || v->target==j->count) return;
    dir = v->target>j->count;                  // 实时追踪有限目标，不累计旧误差
    if (j->direction!=dir) { j->direction=dir; j->delay=2; return; }
    if ((dir && j->count>=JOG_LIMIT_PULSES) || (!dir && j->count<=-JOG_LIMIT_PULSES)) return;
    j->step=1; j->delay=2;                     // 一个上升沿只走一个微步
    j->count+=dir ? 1 : -1;
}
