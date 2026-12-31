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
#define LINK_TIMEOUT 500u    // 150 ms 未收到新帧，判定串口失联
#define KP 20                // 每偏离一个 AB 长度对应的目标步数，初值待整车标定
#define KD 8                 // 每秒移动一个 AB 长度对应的阻尼步数
#define DEADBAND 10          // 静止时允许的中心偏差，AB 总长的千分之十
#define AUTO_MAX 320          // 自动模式单侧最多走 16 脉冲，还受 jog.h 限制

#define STILL_MS 400u        // 球持续偏在同一处这么久才加 1 脉冲
#define STILL_E 10           // 相对起点移动约 3 像素就撤销额外推力
#define SLOW_E 45            // 判断低速的门槛，单位为 E 每秒
#define CENTER_MS 400u       // 在目标附近低速停留多久才提示 CENTER
#define MIN_SUPPORT 7        // 拒绝只看见几像素反光碎片的帧

typedef struct {
    unsigned support;        // 新脚本传有效暗列数，原脚本传估计直径
    int boost, anchor;       // 带符号的额外脉冲、观察起始偏差
    unsigned active, centered, watching, settling;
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
enum {NO_LINK, LOST, FOUND};
int vision_status(const Vision *v, uint32_t now);
int vision_byte(Parser *p, Vision *v, uint8_t byte, uint32_t now);
void auto_tick(Jog *j, unsigned keys, Vision *v, uint32_t now);
#endif
