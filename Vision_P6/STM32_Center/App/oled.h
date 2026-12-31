#ifndef JOG_OLED_H
#define JOG_OLED_H
#include "vision.h"
#include <stdbool.h>                 // 提供 bool 类型

typedef enum {                        // 初始化结果，便于区分总线、地址与写入故障
    OLED_READY,                      // 初始化成功
    OLED_BUS_LOW,                    // SCL 或 SDA 未被拉高
    OLED_NO_ACK,                     // 两个常见地址都没有应答
    OLED_WRITE_ERROR                 // 初始化命令或清屏数据发送失败
} OledStatus;

OledStatus oled_init(void);          // 上电后初始化 128×64 OLED
enum { KEY_DOWN=1, ARMED=2, KEY_STABLE=4 };
int oled_status(int state, int count, const Vision *v, uint32_t now, unsigned flags); // 刷新诊断状态，返回 0 表示通信失败
#endif
