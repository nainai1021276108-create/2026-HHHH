#include "stm32f10x.h"              // F103 寄存器定义与标准外设库
#include "vision.h"                    // 点动参数、状态和按键处理
#include "oled.h"                   // OLED 显示接口

/* 绿色底板 LCD1602 排母 P6，测试时不要插 LCD1602。
   PF0、PF2、PF4、PF6 留给车轮方向控制，不能整组覆盖 GPIOF。 */
#define STEP_PIN GPIO_Pin_5         // PF5，P6 第 12 孔接 HW-434 的 S，脉冲输出
#define DIR_PIN  GPIO_Pin_3         // PF3，P6 第 10 孔接 D，方向输出
#define EN_N     GPIO_Pin_1         // PF1，P6 第 8 孔接 E，低电平使能
#define DRIVE_PINS (STEP_PIN | DIR_PIN | EN_N)  // 仅操作三个步进驱动引脚

static void drive_pins(unsigned high)  // high 中置 1 的驱动引脚将输出高电平
{
    /* BSRR 低 16 位把对应脚置高，高 16 位把对应脚拉低。一次写入同时更新三根线。 */
    GPIOF->BSRR = high | (((uint32_t)DRIVE_PINS & ~high) << 16);  // 仅改 PF1、PF3、PF5，保留其余引脚
}

static Jog axis;                    // 点动状态只在中断中更新，上电全部清零
static volatile unsigned ms;        // 毫秒时钟，中断写、主循环读
static Vision camera;               // 接收中断写入，SysTick 使用最新完整帧
static Parser parser;               // 串口解帧进度
static volatile unsigned display_flags; // 仅给诊断屏使用，不参与控制
static volatile int display_state;  // 给 OLED 的使能状态
static volatile int display_count;  // 给 OLED 的带符号脉冲数

static void setup(GPIO_TypeDef *port, uint16_t pins, GPIOMode_TypeDef mode)  // 批量配置同一端口上的同模式引脚
{
    GPIO_InitTypeDef p;             // 临时保存本组 GPIO 配置
    p.GPIO_Pin = pins;              // 一个或多个引脚的掩码
    p.GPIO_Mode = mode;             // 上拉输入或推挽输出
    p.GPIO_Speed = GPIO_Speed_2MHz; // 设置输出边沿速度，不代表步进脉冲频率
    GPIO_Init(port, &p);            // 将配置写入相应端口
}

static void camera_init(void)
{
    setup(GPIOA, GPIO_Pin_10, GPIO_Mode_IN_FLOATING); // PA10 只收数据，PA9 不驱动
    RCC->APB2ENR |= RCC_APB2ENR_USART1EN;       // 本工程 APB2 时钟 72 MHz
    USART1->CR1=0; USART1->CR2=0; USART1->CR3=0;
    USART1->BRR=625;                            // 72000000 / 115200，8N1
    NVIC_SetPriority(USART1_IRQn, 15);          // 和 SysTick 同优先级，避免读到半帧
    NVIC_EnableIRQ(USART1_IRQn);
    USART1->CR1=USART_CR1_UE|USART_CR1_RE|USART_CR1_RXNEIE;
}

void USART1_IRQHandler(void)
{
    uint32_t sr=USART1->SR;                     // 按芯片要求先读状态再读数据
    uint8_t byte=(uint8_t)USART1->DR;
    if (sr & (USART_SR_ORE|USART_SR_FE|USART_SR_NE|USART_SR_PE)) {
        parser.n=0;                             // 错帧丢弃，等下一个帧头
        camera.valid=0; camera.good=0; camera.target=0;
    } else if (sr & USART_SR_RXNE) {
        vision_byte(&parser,&camera,byte,ms);   // 不在中断中操作 OLED
    }
}

void SysTick_Handler(void)          // 1 ms 定时中断，屏幕刷新期间也能继续发脉冲
{
    unsigned keys = 0;              // 默认没有按键按下
    if (!(GPIOA->IDR & GPIO_Pin_5)) keys |= PLUS;  // PA5 接地为正向
    if (!(GPIOC->IDR & GPIO_Pin_1)) keys |= MINUS; // PC1 接地为反向，两键同时按则锁定
    if (camera.seen && ms-camera.stamp>=LINK_TIMEOUT) camera.seen=0; // 超时不可复用
#if AUTO_SIGN
    auto_tick(&axis,keys,&camera,ms);           // 仅标定后手动编译启用
#else
    jog_tick(&axis, keys);          // 消抖、判断限位、推进当前脉冲时序
#endif
    drive_pins((axis.state == HOLD ? 0u : EN_N) |  // 只有 HOLD 时允许驱动器输出
               (axis.direction ? DIR_PIN : 0u) |   // 更新方向
               (axis.step ? STEP_PIN : 0u));       // 更新脉冲电平
    display_flags = (keys & PLUS ? KEY_DOWN : 0u) |  // 当前是否按住 PA5
                    (axis.ready ? ARMED : 0u) |      // 丢球或断流时撤销
                    (axis.stable >= 200 ? KEY_STABLE : 0u);
    display_count = axis.count;     // 主循环只负责显示，避免在中断中写 OLED
    display_state = axis.state;       // 让主循环读到当前使能或锁定状态
    ++ms;                           // 给主循环提供毫秒计时
}

int main(void)                        // 完成硬件初始化后，主循环只处理显示
{
    int screen;                     // 屏幕是否可以正常通信
    unsigned last;                  // 最近一次刷新 OLED 的时刻
    RCC->APB2ENR |= RCC_APB2ENR_IOPAEN | RCC_APB2ENR_IOPBEN |
                    RCC_APB2ENR_IOPCEN | RCC_APB2ENR_IOPFEN; // 开启 A、B、C、F 端口时钟
    drive_pins(EN_N);               // 切换为输出前先预置禁用，DIR 和 STEP 都为低
    setup(GPIOF, DRIVE_PINS, GPIO_Mode_Out_PP);  // 将 EN、DIR、STEP 切换为推挽输出
    GPIOC->BRR = GPIO_Pin_3;        // PC3 拉低，保持行走驱动待机
    setup(GPIOC, GPIO_Pin_3, GPIO_Mode_Out_PP);  // 保持 PC3 输出低电平
    GPIOA->BRR = GPIO_Pin_3 | GPIO_Pin_7;  // 两个车轮的 PWM 引脚均输出低电平
    setup(GPIOA, GPIO_Pin_3 | GPIO_Pin_7, GPIO_Mode_Out_PP);  // 禁止两个车轮的 PWM 输出
    setup(GPIOA, GPIO_Pin_5, GPIO_Mode_IPU); // 正向键，内部上拉
    setup(GPIOC, GPIO_Pin_1, GPIO_Mode_IPU); // 反向键，内部上拉
    SystemCoreClockUpdate();        // 从寄存器重新计算当前主频
    if (SystemCoreClock != 72000000u || SysTick_Config(SystemCoreClock / 1000u))  // 校验 72 MHz 主频，配置 1 ms 系统节拍
        for (;;) { }                // 主频不对或节拍配置失败，保持驱动禁用
    camera_init();                  // 只开启接收，不向摄像头发命令
    while (ms < 120u) __WFI();      // 等待 OLED 上电稳定
    screen = (oled_init() == OLED_READY); // 无屏幕时仍可点动
    last = ms - 200u;               // 使第一次循环立即刷新屏幕
    for (;;) {                        // 一直循环，按键和电机由定时中断处理
        if (screen && ms - last >= 100u) { // 每隔约 100 ms 更新一次
            int state, count;
            unsigned flags;
            Vision snap;
            __disable_irq();                    // 只复制快照，避免显示时拼到不同帧
            snap=camera; flags=display_flags; state=display_state; count=display_count; last=ms;
            __enable_irq();
            screen=oled_status(state,count,&snap,last,flags);
        }
        __WFI();                    // 等下一次中断，避免空转
    }
}
