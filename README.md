# 2026-HHHH
26电赛H题工程，目前正在改善中

## 当前使用的版本

原色钢球与白槽，OpenMV H7 Plus 通过串口给 STM32F103ZET6 发送球位，P6 接步进驱动。主控保留 PA5 一键回中、丢球待机和 PC1 禁用锁定。未接入 ESP32-CAM，车轮驱动保持待机。

| 用途 | 入口 |
|---|---|
| 相机程序 | [07_fusion.py](Vision_P6/OpenMV/07_fusion.py) · [识别与实测说明](Vision_P6/07_钢球定位.md) |
| 主控程序 | [Keil P6_Profile](Vision_P6/STM32_Profile/P6_Profile.uvprojx) · [参数](Vision_P6/STM32_Profile/App/vision.h) · [说明](Vision_P6/STM32_Profile/使用说明.md) |
| 接线 | [P6 与相机接线图](Vision_P6/wiring.png) · 图底按键为旧版点动，本版以主控说明为准 |
| 旧版对照 | [06_center.py](Vision_P6/OpenMV/06_center.py) · 其余 STM32 目录和 OpenMV/main.py 保留作历史参考 |
| 测试 | [Tests](Vision_P6/Tests) · 电脑上使用模拟数据，不操作硬件 |

### 联调顺序

1. 固定相机并调平水管。先只接 Micro USB，用 OpenMV IDE 直接运行 07_fusion.py。检查空槽、静止五点和动态滚动。脚本默认通过 P4 发数据，首次测试可拔下 P4。
2. Keil MDK 使用 ARM Compiler 5 编译 P6_Profile。工程含启动文件和标准外设库，构建产物由本地生成。已在使用 P6_Profile 的板子无需重新烧录。
3. 断电接线并共地。启动后先在 AUTO OFF 核对 E。手离开后按 PA5，球丢失时保持当前指令位置，重新检测成功会自行继续。再次按 PA5 关闭。PC1 取消保持力，需支撑机构，复位后重新确认水平零点。

### 电脑测试

在仓库根目录用 Python 3 和 GCC 运行。以下为 Windows PowerShell 命令。

```powershell
python -B Vision_P6/Tests/fusion_test.py
New-Item -ItemType Directory -Force Vision_P6/STM32_Profile/Build
Set-Location Vision_P6
python -B Tests/fusion_stream.py STM32_Profile/Build/frames.bin
gcc -std=c99 -Wall -Wextra -ISTM32_Profile/App Tests/fusion_receiver.c STM32_Profile/App/vision.c -o STM32_Profile/Build/receiver.exe
./STM32_Profile/Build/receiver.exe STM32_Profile/Build/frames.bin
gcc -std=c99 -Wall -Wextra -ISTM32_Profile/App Tests/profile_test.c STM32_Profile/App/vision.c -o STM32_Profile/Build/profile.exe
./STM32_Profile/Build/profile.exe
```

### 多人协作

从 main 建功能分支。相机修改请附空槽误检次数、五点 E、GOOD/25、GAP 和实机帧率，控制修改请附方向、限位和丢球恢复结果。提交前运行对应测试。库文件保留原厂文件头。请勿提交个人截图、设备凭据、IDE 用户布局及本地编译产物。
