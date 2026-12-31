#include "stm32f10x.h"                     // F103 端口寄存器和 SysTick 计数器
#include "oled.h"                          // 屏幕初始化和显示接口
#include "jog.h"                           // 与点动控制共用行程限位值

/* SSD1306 128x64。PB1 接 SCL，PC5 接 SDA，开漏输出由模块上拉到 3.3 V。
   OLED 和 PB10/PB11 上的 MPU6050 使用独立总线。 */
#define SCL_PORT GPIOB                     // 时钟信号所在端口
#define SCL_PIN GPIO_Pin_1                 // PB1 接 SCL
#define SDA_PORT GPIOC                     // 数据信号所在端口
#define SDA_PIN GPIO_Pin_5                 // PC5 接 SDA
static unsigned address_byte;              // 屏幕的七位地址左移一位，最低位为写方向

static void wait_bus(void)                 // 用递减的 SysTick 做短延时，不改变步进时钟
{
    uint32_t start = SysTick->VAL;         // 记录延时起点
    uint32_t reload = SysTick->LOAD + 1u;  // 包含从 0 到重装值的完整周期
    uint32_t elapsed;                      // 已经过的时钟周期数
    do {
        uint32_t current = SysTick->VAL;   // 读取当前倒计时
        elapsed = start >= current ? start - current : start + reload - current; // 若期间发生重装，补上一个周期
    } while (elapsed < 360u);      // 核心时钟 72 MHz，保持 I²C 电平至少 5 微秒
}

static bool bus_idle(void)                 // 读引脚实际电平判断总线是否空闲
{
    return (SCL_PORT->IDR & SCL_PIN) && (SDA_PORT->IDR & SDA_PIN); // 两条线都为高时才允许起始
}

static void stop_bus(void)                 // 产生 I²C 停止条件
{
    SDA_PORT->BRR = SDA_PIN; wait_bus();   // 先拉低数据线
    SCL_PORT->BSRR = SCL_PIN; wait_bus();  // 释放时钟线，使 SCL 回到高电平
    SDA_PORT->BSRR = SDA_PIN; wait_bus();  // SCL 高时释放 SDA，结束本次传输
}

static int write_byte(unsigned value)      // 传输八位，然后读取第九拍应答
{
    unsigned bit;                          // 当前要发送的位掩码
    int ack;                               // 屏幕应答返回 1
    for (bit=0x80; bit; bit >>= 1) {       // 从最高位开始，逐位向右移动
        if (bit & value) SDA_PORT->BSRR = SDA_PIN; // 发送 1 时释放 SDA，由上拉电阻拉高
        else SDA_PORT->BRR = SDA_PIN;      // 发送 0 时主动拉低 SDA
        wait_bus();                        // 等数据稳定
        SCL_PORT->BSRR = SCL_PIN; wait_bus(); // SCL 为高，屏幕采样这一位
        SCL_PORT->BRR = SCL_PIN; wait_bus(); // 拉低时钟，准备下一位
    }
    SDA_PORT->BSRR = SDA_PIN; wait_bus();  // 八位发完，将数据线交给屏幕
    SCL_PORT->BSRR = SCL_PIN; wait_bus();  // 第九个时钟周期读取 ACK
    ack = (SCL_PORT->IDR & SCL_PIN) && !(SDA_PORT->IDR & SDA_PIN); // SCL 为高且屏幕拉低 SDA 才是应答
    SCL_PORT->BRR = SCL_PIN; wait_bus();   // 结束第九个时钟周期
    return ack;                            // 把应答结果传给上层
}

static int transmit(unsigned control, const unsigned char *data, unsigned count) // control 为 0 表示命令，0x40 表示像素数据
{
    unsigned i;                            // 当前字节序号
    int ok;                                // 记录每次写入是否成功
    if (!bus_idle()) return 0;             // 总线被拉低时放弃本次发送
    SDA_PORT->BRR = SDA_PIN; wait_bus();   // SCL 高时拉低 SDA，产生起始信号
    SCL_PORT->BRR = SCL_PIN; wait_bus();   // 拉低 SCL，准备发地址
    ok = write_byte(address_byte);         // 首先发送屏幕地址和写方向
    if (count && ok) ok = write_byte(control);   // count 为 0 时只探测屏幕地址
    for (i=0; i<count && ok; ++i) ok = write_byte(data[i]); // 一旦没有应答就停止发送后续数据
    stop_bus();                            // 无论有无应答，都释放总线
    return ok;                             // 返回这次传输的结果
}

static int page_at(unsigned page)          // 把显示位置移到指定页的第 0 列
{
    unsigned char cmd[3] = {0, 0, 0x10};   // 后两个字节将列地址的低四位和高四位清零
    cmd[0] = (unsigned char)(0xb0u | page); // 页号 0 到 7，每页高 8 个像素
    return transmit(0, cmd, 3);            // 作为命令发出三个字节
}

OledStatus oled_init(void)                 // 仅在主控上电后执行一次
{
    static const unsigned char init[] = {  // SSD1306 的上电命令表
        0xae,0xd5,0x80,0xa8,0x3f,0xd3,0,0x40,0x8d,0x14,0x20,0x02, // 关屏、时钟、行数、起始行、电荷泵和页寻址
        0xa1,0xc8,0xda,0x12,0x81,0x7f,0xd9,0xf1,0xdb,0x40,0xa4,0xa6 // 扫描方向、对比度、预充电和正常显示模式
    };
    static const unsigned char blank[128] = {0}; // 一页空白像素，用于清屏
    static const unsigned char on = 0xaf;  // 清屏后再打开显示
    unsigned page;                         // 当前清屏页号
    GPIO_InitTypeDef cfg;                  // SCL、SDA 共用配置结构
    SCL_PORT->BSRR = SCL_PIN;              // 切换成开漏前预置时钟线为释放状态
    SDA_PORT->BSRR = SDA_PIN;              // 预置数据线为释放状态
    cfg.GPIO_Mode = GPIO_Mode_Out_OD;      // 开漏允许屏幕在应答时拉低 SDA
    cfg.GPIO_Speed = GPIO_Speed_2MHz;      // 设置 GPIO 输出速度
    cfg.GPIO_Pin = SCL_PIN;                // 先配置时钟线
    GPIO_Init(SCL_PORT, &cfg);             // 应用 PB1 配置
    cfg.GPIO_Pin = SDA_PIN;                // 再配置数据线
    GPIO_Init(SDA_PORT, &cfg);             // 应用 PC5 配置
    wait_bus();                            // 等待上拉稳定
    if (!bus_idle()) return OLED_BUS_LOW;  // 总线没有恢复为高时报告故障

    address_byte = 0x3c << 1;              // 优先探测地址 0x3C
    if (!transmit(0, 0, 0)) {              // 空写仅探测屏幕是否应答
        address_byte = 0x3d << 1;          // 若失败，再试 0x3D
        if (!transmit(0, 0, 0)) return OLED_NO_ACK; // 两个地址都没有应答
    }
    if (!transmit(0, init, sizeof init)) return OLED_WRITE_ERROR; // 发送配置命令
    for (page=0; page<8; ++page)           // 依次清除 8 页显示内存
        if (!page_at(page) || !transmit(0x40, blank, sizeof blank)) return OLED_WRITE_ERROR; // 写入一页零值，失败就退出
    return transmit(0, &on, 1) ? OLED_READY : OLED_WRITE_ERROR; // 开屏，返回初始化结果
}

static const char alphabet[] = " -0123456789ABDEFILMNOPRSUYCGHTWKXV"; // 字符顺序必须与下方点阵一一对应
static const unsigned char glyph[][5] = {  // 每个字符用五列点阵，最低位对应上方像素
    {0,0,0,0,0},{8,8,8,8,8},               // 空格和负号
    {62,65,65,65,62},{0,66,127,64,0},{98,81,73,73,70},{34,65,73,73,54}, // 数字 0 1 2 3
    {24,20,18,127,16},{39,69,69,69,57},{60,74,73,73,48},{1,113,9,5,3}, // 数字 4 5 6 7
    {54,73,73,73,54},{6,73,73,41,30},      // 数字 8 9
    {126,9,9,9,126},{127,73,73,73,54},{127,65,65,34,28},{127,73,73,73,65}, // 字母 A B D E
    {127,9,9,9,1},{0,65,127,65,0},{127,64,64,64,64},{127,2,12,2,127}, // 字母 F I L M
    {127,2,4,8,127},{62,65,65,65,62},{127,9,9,9,6},{127,9,25,41,70}, // 字母 N O P R
    {38,73,73,73,50},{63,64,64,64,63},{7,8,112,8,7}, // 字母 S U Y
    {62,65,65,65,34},{62,65,73,73,58},{127,8,8,8,127},{1,1,127,1,1},{63,64,56,64,63}, // 字母 C G H T W
    {127,8,20,34,65},{99,20,8,20,99},{31,32,64,32,31} // 字母 K X V
};

static int line(unsigned page, const char *text) // 按页写一行字符，未使用的区域自动清空
{
    unsigned char pixels[12*6] = {0};      // 每行最多 12 字符，每字 5 列加一列间隔
    unsigned i, k, j;                      // 字符位置、字库序号、点阵列号
    for (i=0; i<12 && text[i]; ++i) {      // 显示到字符串结尾或第 12 个字符为止
        for (k=0; alphabet[k] && alphabet[k]!=text[i]; ++k) { } // 在字符表查找字形序号
        if (alphabet[k])                   // 字库没有的字符保持空白
            for (j=0; j<5; ++j) pixels[6*i+j] = glyph[k][j]; // 复制五列，保留一列空隙
    }
    return page_at(page) && transmit(0x40, pixels, sizeof pixels); // 整行覆盖，防止旧数字残留
}

static int number_line(unsigned page, const char *prefix, int value) // 显示固定前缀和有符号整数
{
    char text[13], reverse[10];            // 12 个显示字符加结束符，另存逆序数字
    unsigned i=0, n=0, mag=(value<0) ? 0u-(unsigned)value : (unsigned)value; // 取无符号绝对值，单独处理负号
    while (*prefix) text[i++] = *prefix++; // 先写入 CMD、BALL X 或 E 前缀
    if (value<0) text[i++]='-';            // 负方向显示负号
    do {
        reverse[n++] = (char)('0'+mag%10u); // 从个位开始收集数字
        mag /= 10u;                        // 移除已处理的个位
    } while (mag);                         // 用 do 循环确保数值 0 也能显示
    while (n && i<12) text[i++] = reverse[--n]; // 倒序取出得到正常阅读顺序
    text[i]=0;                             // 添加 C 字符串结束符
    return line(page,text);                // 输出格式化后的整行
}
int oled_status(int state, int count, const Vision *v, uint32_t now)
{
    int link = vision_status(v,now);             // 断线与未识别分开提示
    const char *mode;
    if (state==LOCKED) mode="STOP RESET";       // 自动模式 PC1 禁用后保持锁定
    else if (AUTO_SIGN) {
        if (!v->enabled) mode="AUTO OFF";    // 已关闭，必须再按 PA5 才会调节
        else if (link!=FOUND || v->good<RESUME_FRAMES || !v->active)
            mode="AUTO WAIT";                // 开关仍开着，找到球会自动继续
        else if (v->centered) mode="CENTER";    // 位置和速度同时符合要求并持续 400 ms
        else if (v->braking) mode="AUTO BRAKE"; // 预计停车距离接近剩余路程
        else if (v->unwinding || v->ramping) mode="AUTO RAMP"; // 平滑调整目标
        else if (count!=v->target) mode="AUTO MOVE";
        else if (count==AUTO_MAX || count== -AUTO_MAX) mode="AUTO LIMIT";
        else if (v->settling) mode="AUTO NEAR";
        else if (v->watching) mode="AUTO TRIM"; // 等待观察球是否开始滚动
        else mode="AUTO TRACK";               // 球仍在运动，继续测位置与速度
    }
    else if (count>=JOG_LIMIT_PULSES || count<=-JOG_LIMIT_PULSES) mode="MAN LIMIT";
    else mode=state==HOLD ? "MAN HOLD" : "MAN OFF";
    if (!line(0,mode)) return 0;                 // 第 1 行，电机模式与保持状态
    if (link==FOUND) {
        if (!number_line(2,"BALL X ",v->x)) return 0;  // 第 2 行，横向像素
        if (!number_line(3,"E ",v->error)) return 0;   // 第 3 行，沿槽有符号偏差
    } else {
        if (!line(2,link==NO_LINK ? "NO LINK" : (link==STALE ? "OLD DATA" : "LOST"))) return 0;
        if (!line(3,"E --")) return 0;           // 清除上一帧数值，避免把丢球当成居中
    }
    if (AUTO_SIGN && v->enabled && link==FOUND && v->good>=RESUME_FRAMES && v->active) {
        if (!number_line(5,"TGT ",v->target)) return 0; // 只在实际控制时显示目标
    } else if (!line(5,"TGT --")) return 0;
    if (!number_line(6,"CMD ",count)) return 0; // 已发出的净脉冲数
    if (link==FOUND && v->active) {
        if (!number_line(4,"V ",v->speed)) return 0;  // 球速，正值为向右
    } else if (!line(4,"V --")) return 0;
    return number_line(7,"WAIT ",v->pauses);     // 本轮因视觉数据中断而暂停了几次
}
