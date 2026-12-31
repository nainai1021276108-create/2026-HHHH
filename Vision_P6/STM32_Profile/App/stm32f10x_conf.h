#ifndef STRAIGHT_STM32_CONF_H
#define STRAIGHT_STM32_CONF_H
#include "stm32f10x_gpio.h"          // 本工程只使用 GPIO 标准库，其余外设直接访问寄存器
#define assert_param(expr) ((void)0) // 关闭标准库参数断言，点动参数在 jog.h 另行检查
#endif
