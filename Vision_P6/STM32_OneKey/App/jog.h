#ifndef JOG_H
#define JOG_H

/* 手动点动改下面两行数字，自动模式参数在 vision.h，保存后用 Keil 全部重新编译、下载。
   电机轴指令角度 = 本次脉冲数 × 电机整步角 ÷ 驱动细分数。
   若整步角为 1.8°、拨码为 1/16，4、8、16、32 个脉冲分别对应 0.45°、0.9°、1.8°、3.6°。
   平衡杆的角度还取决于机械传动，不能用轴角直接代替。 */
#ifndef JOG_PULSES_PER_TAP
#define JOG_PULSES_PER_TAP  80     // 每次点按发几个脉冲。先试 8 或 16，数值越大单次转角越大
#endif
#ifndef JOG_LIMIT_PULSES
#define JOG_LIMIT_PULSES   3200     // 从开机位置向任一方向最多走多少脉冲。正负两侧共用此值，装杆前先核对机械行程
#endif

/* OLED 每行最多 12 个字符，给 CMD、空格和负号预留 5 个。 */
#if JOG_PULSES_PER_TAP < 1 || JOG_PULSES_PER_TAP > 9999999
#error "JOG_PULSES_PER_TAP must be a positive integer with at most 7 digits"
#endif
#if JOG_LIMIT_PULSES < 1 || JOG_LIMIT_PULSES > 9999999
#error "JOG_LIMIT_PULSES must be a positive integer with at most 7 digits"
#endif

enum { PLUS=1, MINUS=2, BOTH=3 };  // 按键用两位表示，正向为 01，反向为 10，同时按下为 11
enum { OFF, HOLD, LOCKED };        // 上电禁用、通电保持、双键锁定（需复位）

typedef struct {                      // 一台步进电机的完整点动状态
    int state;                     // 当前使能状态，静态变量上电为 OFF
    int count;                     // 已发出的带符号脉冲数，只记录指令，不反馈轴的实际位置
    int direction;                 // DIR 电平，1 使计数增加，0 使计数减少
    int step;                      // STEP 当前电平，每次由低变高走一个微步
    unsigned ready;                // 松开并消抖完成后置 1，防止长按连续触发
    unsigned key;                  // 最近一次采样的按键组合
    unsigned stable;               // 该组合连续保持的毫秒数
    unsigned remaining;            // 本次点动还需要发送的上升沿数量
    unsigned delay;                // 到下一次电平切换还要等待的毫秒数
} Jog;

void jog_tick(Jog *j, unsigned keys);  // 由 SysTick 每毫秒调用一次
#endif
