# 钢球平衡装置使用与调试

**先看相机，再看主控，最后接通电机。** 当前版本用 F103ZET6，不需要 F407 或 ESP32-CAM。下表中的两个入口分别在两台设备上运行。

| 顺序 | 进入的文件夹 | 要打开的文件 |
|---|---|---|
| 1 | [00__ACTIVE__OpenMV](00__ACTIVE__OpenMV) | [00__ACTIVE__07_fusion.py](00__ACTIVE__OpenMV/00__ACTIVE__07_fusion.py) |
| 2 | [00__ACTIVE__STM32_Profile](00__ACTIVE__STM32_Profile) | [00__ACTIVE__P6_Profile.uvprojx](00__ACTIVE__STM32_Profile/00__ACTIVE__P6_Profile.uvprojx) |

## 1　只接摄像头，看识别是否可靠

1. 在 GitHub 仓库首页点 **Code → Download ZIP** 并完整解压，或用 Git 克隆。若已打开旧路径下的文件，先保存自己的改动，关闭旧标签页，从上表重新打开。
2. 先断开电机电源和 P4，固定相机，使整条水管和两端都在画面内。用 Micro USB 数据线连接电脑，启动 OpenMV IDE，按 Ctrl+O 选择上表中的相机脚本，点左下角插头，再点绿色三角。等约两秒，右侧看画面，底部打开“串行终端”。红色停止键能结束运行。
3. 先空槽观察。期望没有球心十字，连续三组都为 `GOOD=0/25`。再依次把球放在左端、偏左、实物中心、偏右、右端。移球后跳过第一组，检查十字在球心，E 从负到正，中心接近 0。当前标定约为 −490、−260、0、+260、+500。静止时建议每处连续三组达到 24/25 以上。
4. 在正常光和偏暗环境下各慢滚一次，观察 E 是否连续。取走球后应显示无效状态。若空槽有假球或滚动频繁丢失，先按 [视觉调试表](00__ACTIVE__07_钢球定位.md) 排查，再试电机。
5. 联调时脚本开头保持 `SEND_UART = True`，画面应显示 TX。IDE 临时运行的脚本在断电后需要重新运行。旧版 `main.py` 和 `01_preview.cmd` 都不会启动当前识别程序。

## 2　编译和下载 F103 主控

1. 保持电机电源断开，使用原有下载器连接主控。用 Keil µVision 打开上表的 `.uvprojx`。同名的 `.uvoptx` 随工程保留，无需单独运行。
2. 确认目标栏为 **P6_Profile**，芯片为 STM32F103ZE，使用 ARM Compiler 5。选择 **Project → Rebuild all target files**。看到 0 Error(s) 后再下载。编译文件在 `Build/P6_Profile.hex`，仓库不提交 Build 目录。
3. 确认下载器设置匹配实物。当前工程配置为 ST-Link。选择 **Flash → Download**，完成后复位，保持 PA5 松开，OLED 应显示 AUTO OFF。若只换了相机脚本且主控已是本版，可跳过烧录。

## 3　接线与第一次回中

[打开接线图](00__ACTIVE__wiring.png)　图底按键文字属于早期点动版，请按下面的操作。

| 起点 | 接到 | 作用 |
|---|---|---|
| OpenMV P4 | F103 PA10 | 单向发送球位，115200、8N1 |
| OpenMV GND | F103 GND | 两板共地，OpenMV 由 Micro USB 单独供电，P5 留空 |
| P6 第 8、10、12 孔 | 驱动板 E、D、S | 分别为 PF1 使能、PF3 方向、PF5 步进 |

1. 断电后接线，确认 PA10 没有另一个串口发送端。先不接通电机电源，给主控和相机供电，重新运行相机脚本。保持 AUTO OFF，检查 OLED 的 BALL X、E 与 IDE 方向一致，取走球应出现 LOST。此时 TGT 显示两个短横线是正常的。
2. 确认上一步正常，断电后接好电机和驱动供电。支撑机构，把水管摆回水平零位，再上电并启动相机程序。开机位置就是指令零位，系统没有角度编码器。
3. 先从 E 约 +100 的位置试。手离开机构后轻按一次 **PA5** 并松开。球在右侧时右端应抬高，球向左滚，E 逐渐减小。再测试左侧。方向反了、球卡住或机构接近碰撞时立即停止测试。
4. 再按 **PA5** 关闭自动，已使能时保留保持力。**AUTO WAIT 仍在自动模式**，丢球只暂停新脉冲，重新收到 5 个有效新帧后会自行继续。伸手前先确认 AUTO OFF。
5. **PC1** 禁用驱动并锁定到复位，保持力会消失。支撑好机构，排除原因后重新调平、复位。单侧 ±3200 是软件脉冲限位，无法检测实际轴角或机械卡死。

## 4　出现问题先看哪一项

| 现象 | 先检查 |
|---|---|
| 画面有球但一直 LOW 或 SHAPE | 核对相机位置、槽轴线 A/B 和球径。C 是相对对比度百分比。每次只改一个参数，停止后重新运行脚本。 |
| 画面频繁 TWO 或 CIRCLE | 检查反光和端部阴影。H 为本组通过圆验证的次数。检查 GAP 是否接近 110 ms。 |
| OLED 显示 NO LINK | 确认脚本正在运行并显示 TX，检查 P4 → PA10、共地和串口冲突。400 ms 没有新帧会进入此状态。 |
| 频繁 OLD DATA 或 AUTO WAIT | 120 ms 无新帧会暂停。看相机 GAP、GOOD 和 OLED 的 WAIT 数字，再查线缆。 |
| TGT 和 CMD 相等，球仍没动 | 两者是目标步数和已发净步数。观察水管端部是否真的抬高，检查驱动使能、传动空程和卡球。 |
| 球刚滚就退回或冲过中心 | 记录 E、V、WAIT、TGT、CMD，先区分丢球和 AUTO BRAKE。参照 [主控调参表](00__ACTIVE__STM32_Profile/00__ACTIVE__使用说明.md) 一次只改一项。 |

## 5　协作时修改哪个文件

| 想改的功能 | 文件 |
|---|---|
| 球心标定、曝光、灰度差、双边缘、霍夫圆 | [相机脚本](00__ACTIVE__OpenMV/00__ACTIVE__07_fusion.py) |
| 回中方向、速度、制动、限位、死区 | [vision.h](00__ACTIVE__STM32_Profile/App/vision.h) · 机械脉冲限位还受 [jog.h](00__ACTIVE__STM32_Profile/App/jog.h) 约束 |
| 解帧、运动规划、丢球恢复、步进控制 | [vision.c](00__ACTIVE__STM32_Profile/App/vision.c) |
| GPIO、接收中断、定时中断 | [main.c](00__ACTIVE__STM32_Profile/App/main.c) |
| OLED 页面和字库 | [oled.c](00__ACTIVE__STM32_Profile/App/oled.c) |

修改 Python 后重新运行，修改 C 或头文件后重新编译并下载。电脑模拟测试命令见 [仓库首页](../README.md)。旧工程 STM32、STM32_Check、STM32_Center、STM32_Smooth、STM32_OneKey 仅用于对照。保留 App 和 Vendor 内部文件名，方便 Keil 和测试工具定位依赖。
