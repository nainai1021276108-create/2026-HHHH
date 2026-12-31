# 2026-HHHH
26电赛H题工程，目前正在改善中

## 第一次使用，先打开这两个文件

当前硬件为原色钢球、白槽、OpenMV H7 Plus 和 STM32F103ZET6。主控通过 P6 控制步进电机，车轮驱动待机。**先下载或克隆整个仓库，再进入 Vision_P6。** 当前入口统一以 `00__ACTIVE__` 开头。

| 在哪里打开 | 选择的文件 | 怎么用 |
|---|---|---|
| OpenMV IDE | [00__ACTIVE__07_fusion.py](Vision_P6/00__ACTIVE__OpenMV/00__ACTIVE__07_fusion.py) | 先接 Micro USB，连接相机，点绿色运行键，看画面和串行终端 |
| Keil µVision | [00__ACTIVE__P6_Profile.uvprojx](Vision_P6/00__ACTIVE__STM32_Profile/00__ACTIVE__P6_Profile.uvprojx) | 选 P6_Profile，编译并下载到 F103。已经烧录同一版时无需重复下载 |

**[按步骤接线、运行和排查故障](Vision_P6/README.md)** · [视觉标定](Vision_P6/00__ACTIVE__07_钢球定位.md) · [主控调参](Vision_P6/00__ACTIVE__STM32_Profile/00__ACTIVE__使用说明.md) · [接线图](Vision_P6/00__ACTIVE__wiring.png)

- 按键以当前主控为准。PA5 轻按一次开启，再按一次关闭。PC1 禁用驱动并锁定，保持力会消失。接线图底部的正反点动说明只适用于旧版。
- 相机目录里的 `main.py` 是早期程序。Keil 同名的 `.uvoptx` 为配套设置，请打开 `.uvprojx`。无前缀的 STM32 文件夹是历史工程。
- 修改识别参数看相机脚本开头。修改回中参数看 [vision.h](Vision_P6/00__ACTIVE__STM32_Profile/App/vision.h)，控制逻辑看 [vision.c](Vision_P6/00__ACTIVE__STM32_Profile/App/vision.c)。
- 新版本切换入口时，同步更新前缀、文档链接和测试路径。每次修改后检查差异，运行对应测试，提交并推送到本仓库，核对远端提交。协作分支请通过 PR 合入 main。

### 电脑测试

在仓库根目录用 Python 3 和 GCC 运行。以下为 Windows PowerShell 命令。

```powershell
python -B Vision_P6/Tests/fusion_test.py
New-Item -ItemType Directory -Force Vision_P6/00__ACTIVE__STM32_Profile/Build
Set-Location Vision_P6
python -B Tests/fusion_stream.py 00__ACTIVE__STM32_Profile/Build/frames.bin
gcc -std=c99 -Wall -Wextra -I00__ACTIVE__STM32_Profile/App Tests/fusion_receiver.c 00__ACTIVE__STM32_Profile/App/vision.c -o 00__ACTIVE__STM32_Profile/Build/receiver.exe
./00__ACTIVE__STM32_Profile/Build/receiver.exe 00__ACTIVE__STM32_Profile/Build/frames.bin
gcc -std=c99 -Wall -Wextra -I00__ACTIVE__STM32_Profile/App Tests/profile_test.c 00__ACTIVE__STM32_Profile/App/vision.c -o 00__ACTIVE__STM32_Profile/Build/profile.exe
./00__ACTIVE__STM32_Profile/Build/profile.exe
```

### 多人协作

从 main 建功能分支。相机修改请附空槽误检次数、五点 E、GOOD/25、GAP 和实机帧率，控制修改请附方向、限位和丢球恢复结果。提交前运行对应测试。库文件保留原厂文件头。请勿提交个人截图、设备凭据、IDE 用户布局及本地编译产物。
