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
#define BRAKE_MS 6u          // 接近中心或快速滚入时的回退间隔，单位 ms
#define STOP_MS 120u         // 再次停住时结束撤补偿的观察时间
#if UNWIND_MS < 1 || BRAKE_MS < 1
#error "UNWIND_MS must be positive"
#endif
#define SLOW_E 45            // 判断低速的门槛，单位为 E 每秒
#define CENTER_MS 400u       // 在目标附近低速停留多久才提示 CENTER
#define MIN_SUPPORT 7        // 拒绝只看见几像素反光碎片的帧

typedef struct {
    unsigned enabled;        // PA5 切换的运行开关，丢球待机时仍保持开启
    unsigned support;        // 新脚本传有效暗列数，原脚本传估计直径
    int boost, anchor;       // 带符号的额外脉冲、观察起始偏差
    int start_dist, start_boost; // 最近一次加力时的绝对偏差和补偿量
    unsigned ramping;          // 正在限制目标回退速度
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
