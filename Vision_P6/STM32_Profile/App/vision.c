#include "vision.h"

static int clip(int x, int limit)              // 对称限幅，防止过大的目标值
{
    return x > limit ? limit : (x < -limit ? -limit : x);
}

int vision_status(const Vision *v, uint32_t now)
{
    if (!v->seen || now-v->stamp >= LINK_TIMEOUT) return NO_LINK;
    if (now-v->stamp >= FRAME_MAX_MS) return STALE; // 串口尚未超时，但禁止按旧位置继续走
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
    if (v->rejoin && b[3] && b[10]>=MIN_SUPPORT &&
        (v->saved_e*e<=0 || e-v->saved_e>REJOIN_E || v->saved_e-e>REJOIN_E))
        v->rejoin=0;                            // 恢复期间见到球已移走就放弃旧补偿
    v->support=b[10];
    if (consecutive && v->good && b[3] && b[10]>=MIN_SUPPORT && dt) {
        int delta=(16*e-v->pos_q)/2;            // 先平滑位置，再求速度，保留亚像素分量
        int instant=clip(delta*1000/(16*(int)dt),3000);
        v->pos_q+=delta;
        v->speed=(3*v->speed+instant)/4;        // 速度再滤波，避免小球反光引起急刹
        if (v->good<100) ++v->good;
    } else {
        v->pos_q=16*e;                        // 恢复首帧建立全新的位置基准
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
    v->valid=0; v->good=0;                      // 收到完整坏帧立即暂停，下一包重新计数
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

static int magnitude(int n) { return n<0 ? -n : n; }

// 返回整数平方根。二分法不依赖浮点库，上界覆盖允许的加速度和最大距离。
static int root_speed(int square)
{
    int lo=0, hi=REF_MAX+1;
    while (hi-lo>1) {
        int mid=(lo+hi)/2;
        if (mid*mid<=square) lo=mid;
        else hi=mid;
    }
    return lo;
}

// 球在右边时 E>0，希望它向左滚，所以 ref<0。只有正在向中心滚动才判断停车距离。
static int profile_pd(Vision *v, int e, int speed, unsigned dt)
{
    int dist=magnitude(e), side=e>0 ? 1 : -1;
    int room=dist>DEADBAND ? dist-DEADBAND : 0;
    int square=2*BRAKE_ACCEL*room;               // 允许速度的平方，v²=2as
    int desired=root_speed(square);               // 越接近中心，允许的速度越低
    int inward=-side*speed;
    int rise=(int)((REF_ACCEL*dt+999u)/1000u);
    int relative, drive;
    if (!e || inward<=0) v->braking=0;           // 向外滚时要纠偏，不能误判为制动
    else if (100*inward*inward>=BRAKE_IN*square) v->braking=1;
    else if (100*inward*inward<=BRAKE_OUT*square) v->braking=0;

    if (!e || v->ref*side>0) v->ref=0;           // 过中心后不沿用上一侧的速度
    if (desired>magnitude(v->ref)+rise) desired=magnitude(v->ref)+rise;
    if (v->braking) desired=0;                   // 已到停车距离，停止催球加速
    v->ref=-side*desired;
    relative=speed-v->ref;
    drive=(room ? KP*e : 0)+KD*relative;        // 偏差拉回中心，速度偏差调节倾角
    if (v->braking) drive+=KD*relative/2;         // 制动时加强速度阻尼
    drive+=speed*magnitude(speed)/QUAD_DIV;      // 速度越大，额外阻尼越强
    drive=(drive>=0 ? drive+500 : drive-500)/1000;
    if (!drive && room && !speed) drive=side;       // 克服整数四舍五入产生的附加死区
    return drive;
}

static void pause_center(Vision *v)
{
    if (v->enabled && v->active) {
        v->saved_e=v->last_e;
        v->saved_boost=v->boost;
        v->saved_ref=v->ref;
        v->rejoin=(!v->braking && v->boost && magnitude(v->last_e)>DEADBAND);
        if (v->pauses<9999u) ++v->pauses;        // OLED 能看到短于刷新周期的丢帧
    }
    if (!v->enabled) v->rejoin=0;                // 手动关闭或 PC1 停机不续接
    v->active=v->centered=v->watching=v->settling=0;
    v->anchor=0; v->confirming=v->unwinding=0;
    v->braking=0; v->ref=0; v->brake_left=0;
    v->ramping=0; v->boost=0; v->target=0;       // 只清内部量，暂停期间不发回零脉冲
}

// 按球实际走过的距离分配补偿。时间只用于确认移动和限制变化速度。
static void update_trim(Vision *v, int e, int slow, int count, int pd, int limit)
{
    int dist=magnitude(e), toward=magnitude(v->anchor)-dist;
    uint32_t now=v->stamp;
    if (!e || !v->anchor || ((e<0)!=(v->anchor<0))) {
        v->boost=0; v->anchor=e; v->since=now;      // 过中心后不保留旧方向的补偿
        v->confirming=v->unwinding=0;
        v->watching=(e && slow);
        return;
    }
    if (toward < -STILL_E) {                        // 球向外滚，停止退补偿
        v->confirming=v->unwinding=0;
        v->anchor=e; v->since=now;
    }
    if (!v->unwinding) {
        if (toward>STILL_E) {
            if (!v->confirming) {
                v->confirming=1; v->moved_at=now;
            } else if (now-v->moved_at>=MOVE_MS) {
                v->unwinding=1; v->confirming=0;    // 连续确认，避免一帧跳动就回退
                v->last_move=now; v->anchor=e;
            }
        } else v->confirming=0;
    }
    if (v->unwinding) {
        if (magnitude(v->anchor)-dist>=4) {         // 向内移动约 1 个像素
            v->last_move=now; v->anchor=e;
        }
        if (v->boost && dist<v->start_dist) {
            // 走完 1/4 路程时撤约 1/16 的补偿，走完 1/2 时撤约 1/4。
            // 分两次除法，避免 3200 × 1000² 超出有符号 32 位。
            int span=v->start_dist-DEADBAND;        // 加补偿时必在死区外，span > 0
            int travel=v->start_dist-dist;
            int cut=(v->start_boost*travel/span)*travel/span;
            int keep=v->start_boost-cut;
            v->boost=clip(v->boost,keep);           // 停在半路时不会随时间一直退
        }
        if (slow && now-v->last_move>=STOP_MS) {
            v->unwinding=0; v->anchor=e; v->since=now;
        }
    }
    v->watching=slow && !v->confirming && !v->unwinding && !v->ramping;
    if (!v->watching || count!=v->target) {
        v->since=now;
    } else if (now-v->since>=STILL_MS) {
        if (magnitude(pd+v->boost)<limit) {
            v->boost+=e>0 ? 1 : -1;
            v->start_dist=dist; v->start_boost=magnitude(v->boost);
            v->anchor=e;                           // 最近一次加力位置作为起点
        }
        v->since=now;
    }
}

// 回退时限制整个目标的变化量，包括 PD 与补偿。离中心较远时慢退，接近时允许制动。
static int smooth_target(Vision *v, int goal, int e, unsigned dt)
{
    int old=v->target;
    int retreat=(old>0 && goal<old) || (old<0 && goal>old);
    int crossed=(old*AUTO_SIGN*e>0);               // 球已越过中心，旧倾角会让它继续偏离
    unsigned period=(crossed || magnitude(e)<=BRAKE_E || v->braking)
                    ? BRAKE_MS : UNWIND_MS;
    uint32_t now=v->stamp;
    v->ramping=0;
    if (goal!=old) {
        int steps;
        if (!retreat) period=STEP_FAR_MS;        // 加大倾角时也不允许一次跳到很远的目标
        if (v->period!=period) v->unwind_at=now-dt; // 换挡不能用慢挡攒下的时间猛退
        v->period=period;
        steps=(int)((now-v->unwind_at)/period);
        if (magnitude(goal-old)>steps) {
            v->ramping=1;                          // 保留未满一个脉冲的时间余量
            v->unwind_at+=steps*period;
            return old+clip(goal-old,steps);
        }
    }
    v->unwind_at=now;                               // 静止时不积攒可一次性回退的额度
    return goal;
}

// 控制只在新帧到达时更新。保持期间没有新数据就不积累额外补偿。
static void center_frame(Vision *v, int count)
{
    int e=(v->pos_q+(v->pos_q<0 ? -8 : 8))/16;  // 对称取整，OLED 的 E 仍显示原测量值
    int speed=v->speed, slow=magnitude(speed)<=SLOW_E;
    int inside=magnitude(e)<=(v->centered && slow ? CENTER_EXIT : DEADBAND);
    int limit=AUTO_MAX<JOG_LIMIT_PULSES ? AUTO_MAX : JOG_LIMIT_PULSES;
    unsigned dt=v->active ? v->stamp-v->used : 0;
    int resume=0, pd, target;
    if (v->active && !dt) return;                 // 同一帧不能多次加力
    if (!v->active) {
        v->target=count; v->unwind_at=v->stamp;  // 从已发出的净步数接管
        resume=v->rejoin && v->stamp-v->used<=REJOIN_MS && slow && !inside &&
               v->saved_e*e>0 && magnitude(v->saved_e-e)<=REJOIN_E;
        if (resume) v->ref=v->saved_ref;
        v->rejoin=0;
    }
    v->used=v->stamp; v->active=1; v->last_e=e;
    if (inside && slow && !count && !v->target) {
        if (!v->settling) { v->near_since=v->stamp; v->settling=1; }
        v->centered=(v->stamp-v->near_since>=CENTER_MS);
    } else {
        v->settling=0; v->centered=0;
    }
    if (slow) speed=0;
    pd=profile_pd(v,inside && slow ? 0 : e,speed,dt);
    if (resume) {
        int needed=-AUTO_SIGN*count-pd;           // 仅补足当前保持位置与新指令的差
        if (needed*e>0 && v->saved_boost*e>0) {
            v->boost=clip(needed,magnitude(v->saved_boost));
            v->start_dist=magnitude(e); v->start_boost=magnitude(v->boost);
            v->anchor=e; v->since=v->stamp;       // 重新计时，不补发暂停期间的步数
        }
    }
    update_trim(v,inside ? 0 : e,slow,count,pd,limit);
    if (v->braking && v->boost) {
        // 快球需要提前撤倾角，按时间逐步退，不在一次计算中抹掉所有补偿。
        int release=(int)((dt+v->brake_left)/BRAKE_MS);
        v->brake_left=(dt+v->brake_left)%BRAKE_MS;
        v->boost-=clip(v->boost,release);
    } else v->brake_left=0;
    target=-AUTO_SIGN*(pd+v->boost);
    v->target=smooth_target(v,clip(target,limit),e,dt);
}

// PA5 切换自保持开关。先检测到一次完整松开，避免开机时按住就误启动。
static void auto_switch(Jog *j, unsigned keys, Vision *v)
{
    unsigned down=keys & PLUS;
    if (j->key!=down) {
        j->key=down; j->stable=0;                 // 机械触点抖动，重新计时
    }
    if (j->stable>=KEY_MS) return;                // 稳定的长按不重复切换
    if (++j->stable<KEY_MS) return;
    if (!down) { j->ready=1; return; }           // 完整松开后允许下一次按下
    if (!j->ready) return;
    j->ready=0;
    if (!v->enabled) v->pauses=0;               // 新一轮开始时清零中断次数
    v->enabled=!v->enabled;                      // 只在确认按下的这一刻改变模式
    v->good=0; v->speed=0;                       // 不使用按之前的球位或速度启动
    pause_center(v);                             // 清理补偿，保留电机净计数
}

// 每毫秒调用。丢球暂停与人工关闭都不强制回零。PC1 禁用锁定优先级最高。
void auto_tick(Jog *j, unsigned keys, Vision *v, uint32_t now)
{
    int dir;
    if (keys & MINUS || j->state==LOCKED) {    // PC1 禁用并锁定，需支撑机构后复位
        v->enabled=0; pause_center(v);
        j->state=LOCKED; j->step=0; j->ready=0; return;
    }
    if (j->delay) {                            // STEP 高电平 2 ms，低电平按剩余步数分档
        --j->delay;
        if (!j->delay && j->step) { j->step=0; j->delay=v->low_ms; }
    }
    auto_switch(j,keys,v);                    // 空槽或串口断开时也能开关自动模式
    if (!v->enabled || !AUTO_SIGN ||
        vision_status(v,now)!=FOUND || v->good<RESUME_FRAMES) {
        pause_center(v);
        if (now-v->used>REJOIN_MS) v->rejoin=0; // 彻底过期后不再续接
        // 不清 enabled，不再产生新的 STEP 上升沿
        return;                                // 重新满足连续帧条件就从当前计数继续
    }
    if (j->state==OFF) { j->state=HOLD; j->delay=10; return; }
    center_frame(v,j->count);
    if (j->delay || v->target==j->count) return;
    dir = v->target>j->count;                  // 实时追踪有限目标，不累计旧误差
    if (j->direction!=dir) { j->direction=dir; j->delay=2; return; }
    if ((dir && j->count>=JOG_LIMIT_PULSES) || (!dir && j->count<=-JOG_LIMIT_PULSES)) return;
    {
        int gap=magnitude(v->target-j->count);  // 用剩余指令步数选档，无轴角编码器
        v->low_ms=(gap>=10 ? STEP_FAR_MS : (gap>=4 ? STEP_MID_MS : STEP_NEAR_MS))-2u;
    }
    j->step=1; j->delay=2;                     // 一个上升沿只走一个微步
    j->count+=dir ? 1 : -1;
}
