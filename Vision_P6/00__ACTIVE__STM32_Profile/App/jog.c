#include "jog.h"                     // 单次脉冲数和行程限制在 jog.h 顶部修改

#define DEBOUNCE_MS    25u          // 按下和松开均需稳定 25 ms
#define DIR_SETUP_MS    2u          // 先设方向，再等 2 ms 才发第一个脉冲
#define HALF_PERIOD_MS  2u          // 高低电平各 5 ms，每秒 100 个脉冲。改它调速度，不调角度

void jog_tick(Jog *j, unsigned keys)  // 每毫秒运行一次，keys 的低两位分别对应正、反向键
{
    int room;                       // 沿当前方向到软件边界还能发送的脉冲数

    /* 停止优先于脉冲、换向与按键消抖。禁用后电机会失去保持力。 */
    if (keys == BOTH || j->state == LOCKED) {  // 任意时刻双键都能打断动作，锁定状态一直保留到复位
        j->state = LOCKED;          // 锁定后只能复位重新使能
        j->step = 0;                // 结束当前高电平
        j->remaining = 0;           // 丢弃本次没有发完的脉冲
        return;                       // 立即返回，不再执行下面的点动逻辑
    }

    /* 一次中断只更新当前时刻的电平，不在中断里等待整个动作完成。 */
    if (j->remaining || j->delay) {   // 还有脉冲未发，或正在等待方向建立、高低电平结束
        j->ready = 0;               // 动作中不排队接收下一次点按
        j->stable = 0;              // 动作结束后必须确认按键已松开
        if (j->delay) --j->delay;   // 一次调用过去 1 ms
        if (!j->delay) {              // 只有倒计时结束才能切换 STEP 电平
            if (j->step) {          // 高电平到时，产生下降沿
                j->step = 0;          // 拉低 STEP，不再计步
                j->delay = HALF_PERIOD_MS;  // 即使最后一个脉冲也要留足低电平时间
            } else if (j->remaining) {  // 低电平结束且尚有脉冲时才发下一步
                j->step = 1;        // 产生有效上升沿
                j->count += j->direction ? 1 : -1;  // 每个上升沿只计一次
                --j->remaining;     // 本次还剩多少步
                j->delay = HALF_PERIOD_MS;  // 维持高电平
            }
        }
        return;                     // 发完这一组脉冲后再处理普通按键
    }

    if (keys != j->key) {           // 按键变化，重新开始消抖
        j->key = keys;                // 保存新采样值，供下一毫秒比较
        j->stable = 0;                // 新组合从头累计稳定时间
    }
    if (j->stable < DEBOUNCE_MS) ++j->stable;  // 计满后停止累加，长按也不会溢出
    if (j->stable < DEBOUNCE_MS) return;  // 未达到稳定时间则忽略
    if (!keys) {                      // 两键都已稳定松开
        j->ready = 1;               // 两键都松开后才允许下一次点动
        return;                       // 松开本身不会使电机转动
    }
    if (!j->ready) return;          // 上电按住或持续长按都不会连发
    j->ready = 0;                   // 这一按已处理
    if (j->state == OFF) {            // 上电后第一次有效单键按下
        j->state = HOLD;            // 第一次单键只使能，不主动发送脉冲
        return;                       // 等松开后再次按键才开始点动
    }

    /* 从 +30 向 +32 点动，就算设置每次 10 个脉冲，这次也只发 2 个。 */
    room = (int)JOG_LIMIT_PULSES - (keys == PLUS ? j->count : -j->count);  // 正向剩余为限值减计数，反向为限值加计数
    if (room <= 0) return;          // 已到该方向的边界，仍然允许反向
    j->direction = (keys == PLUS);  // 正向 DIR 为高，反向为低
    j->remaining = (unsigned)room < JOG_PULSES_PER_TAP
                 ? (unsigned)room : JOG_PULSES_PER_TAP;  // 取剩余行程与单次脉冲数中的较小值
    j->delay = DIR_SETUP_MS;        // 下一次中断开始倒计时
}
