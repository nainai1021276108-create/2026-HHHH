#ifndef VISION_H
#define VISION_H
#include <stdint.h>
#include "jog.h"

// 0 保留手动点动。只有确认机械行程、水平零点、钢球运动方向后才能修改。
#ifndef AUTO_SIGN
#define AUTO_SIGN -1        // 正向步进让球往 B 滚填 1，往 A 滚填 -1
#endif
#if AUTO_SIGN != 0 && AUTO_SIGN != 1 && AUTO_SIGN != -1
#error "AUTO_SIGN must be 0, 1 or -1"
#endif
#define KEY_MS 25u           // PA5 按下和松开均需稳定 25 ms，长按只切换一次
#define RESUME_FRAMES 5u     // 开启或丢球后，连续收到 5 个有效新帧才允许调节
#define FRAME_MAX_MS 120u    // 画面太旧就暂停发步进脉冲，不等串口彻底超时
#define LINK_TIMEOUT 400u    // 连续 400 ms 没有新帧，OLED 提示 NO LINK
#if KEY_MS < 1 || RESUME_FRAMES < 1 || RESUME_FRAMES > 100 || FRAME_MAX_MS > LINK_TIMEOUT || FRAME_MAX_MS < 1
#error "Check key and vision timing"
#endif
#define KP 20                // 每偏离一个 AB 长度对应的目标步数，初值待整车标定
#define KD 8                 // 每秒移动一个 AB 长度对应的阻尼步数
#define DEADBAND 20          // 静止时允许的中心偏差，AB 总长的千分之二十
#define AUTO_MAX 3200          // 自动模式单侧最多走 3200 脉冲，还受 jog.h 限制

#define STILL_MS 40u        // 球持续偏在同一处这么久才加 1 脉冲
#define STILL_E 40           // 约 11 像素，只触发位移确认，不直接清空补偿
#define MOVE_MS 40u          // 持续偏离原位置满 40 ms 才确认向中间滚动
#define UNWIND_MS 40u        // 远离中心时，目标回退每个脉冲至少间隔 40 ms
#define BRAKE_E 160          // 距中心约 44 像素以内，允许加快回平和制动
#define BRAKE_MS 6u          // 接近中心或预测需制动时的回退间隔，单位 ms
#define STOP_MS 120u         // 再次停住时结束撤补偿的观察时间
#if UNWIND_MS < 1 || BRAKE_MS < 1
#error "UNWIND_MS must be positive"
#endif
#define SLOW_E 45            // 判断低速的门槛，单位为 E 每秒
#define CENTER_MS 400u       // 在目标附近低速停留多久才提示 CENTER
#define MIN_SUPPORT 7        // 拒绝只看见几像素反光碎片的帧

// 以下速度均为 E 每秒，E=1000 对应整段 AB，当前 1 像素约为 3.65 E。
// 这些是初调值。速度上限约 88 像素/秒，实际球速取决于槽和传动。
#define REF_MAX 320          // 希望球向中心滚动的最高速度
#define REF_ACCEL 800        // 期望速度每秒最多增加多少，减速不受此限制
#define BRAKE_ACCEL 600      // 估计可用减速度，越小越早准备制动
#define BRAKE_IN 85          // 估计停车距离达到剩余距离的 85% 时开始制动
#define BRAKE_OUT 55         // 降到 55% 以下再退出，避免来回切换
#define QUAD_DIV 200         // 高速附加阻尼的除数，越大效果越弱
#define REJOIN_MS 350u       // 从最后控制帧到第 5 个恢复帧的最长继承时间
#define REJOIN_E 30          // 仅同侧且接近原位置，约 8 像素，允许续接
#define CENTER_EXIT 24       // 已居中时多留约 1 像素，抑制边缘来回启停
#define STEP_NEAR_MS 8u      // 剩余 1 到 3 步时的脉冲周期
#define STEP_MID_MS 6u       // 剩余 4 到 9 步
#define STEP_FAR_MS 4u       // 剩余至少 10 步，沿用原版最快速度
#if BRAKE_ACCEL < 1 || BRAKE_ACCEL > 10000 || REF_MAX < 1 || REF_MAX > 3000 || REF_ACCEL < 1 || REF_ACCEL > 10000
#error "Check speed profile"
#endif
#if BRAKE_OUT < 1 || BRAKE_OUT >= BRAKE_IN || BRAKE_IN > 100 || QUAD_DIV < 1 || CENTER_EXIT < DEADBAND
#error "Check braking and center hysteresis"
#endif
#if STEP_FAR_MS < 4 || STEP_MID_MS < STEP_FAR_MS || STEP_NEAR_MS < STEP_MID_MS
#error "Check STEP periods"
#endif
#if AUTO_MAX < 1 || AUTO_MAX > 3200 || KP < 0 || KP > 5000 || KD < 0 || KD > 5000
#error "Check travel and gains"
#endif

typedef struct {
    int pos_q, ref;          // 滤波球位放大 16 倍保存、带方向的期望速度
    unsigned braking;        // 按速度和剩余路程判断是否制动
    unsigned rejoin;         // 等球期间只保存恢复条件，不再发脉冲
    int saved_e, saved_boost, saved_ref; // 最后一次有效控制的状态
    int last_e;              // 上一次控制时用的球位，丢球帧不能覆盖
    unsigned brake_left;     // 分帧制动后剩余的毫秒数
    unsigned period;         // 上一帧目标变化的步进间隔
    unsigned low_ms;         // STEP 高电平结束后应保持低电平的毫秒数
    unsigned pauses;         // 本轮自动调节被无效视觉数据打断的次数
    unsigned enabled;        // PA5 切换的运行开关，丢球待机时仍保持开启
    unsigned support;        // 新脚本传有效暗列数，原脚本传估计直径
    int boost, anchor;       // 带符号的额外脉冲、观察起始偏差
    int start_dist, start_boost; // 最近一次加力时的绝对偏差和补偿量
    unsigned ramping;          // 正在限制目标的变化速度
    unsigned active, centered, watching, settling;
    unsigned confirming, unwinding;            // 确认移动中、逐步减小补偿中
    uint32_t moved_at, unwind_at, last_move;    // 仅用新的视觉帧时间更新
    uint32_t used, since, near_since;
    uint32_t stamp;          // 最近新帧到达时刻，单位 ms
    int x, y, error, speed;  // 像素坐标，偏差为 AB 的千分数，速度为千分数每秒
    int target;              // 相对水平零点的绝对目标脉冲数
    unsigned seq, seen, valid, good; // 序号、收过帧、找到球、连续有效帧数
} Vision;
typedef struct {
    uint8_t buf[12];         // 逐字节接收，凑齐后校验
    unsigned n;
} Parser;
enum {NO_LINK, LOST, FOUND, STALE};
int vision_status(const Vision *v, uint32_t now);
int vision_byte(Parser *p, Vision *v, uint8_t byte, uint32_t now);
void auto_tick(Jog *j, unsigned keys, Vision *v, uint32_t now);
#endif
