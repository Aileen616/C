C__ 小屏幕迁移 — 2026-11-28

屏幕工程已下载到 COM12 上的 TJC3224T124_011R，竖屏 240x320。
原始 C__ 工程选型为 TJC3224T128_011，本次已改为实际连接的 2.4 英寸型号。
下载工具将屏幕系统固件从 S38 更新至 S89；重传后下载成功。

主工程：E:\USART HMI\progects\C__.HMI
屏幕下载文件：E:\USART HMI\progects\C__.tft
本目录 C__.HMI / C__.tft 为此次交付副本。
修改前工程及 H7 显示驱动：C__.before.HMI、hmi.before.c、hmi.before.h。

已迁移的内容：
- X/Y/Z 角速度，单位 °/s，两位小数；无有效数据时显示 --。
- 采样序号和路线运行状态。
- 开始：原按钮 1，初始化完成并对准起点窄线后，直接开始五站路线。
- 停止：原按钮 2，取消路线。
- 初始化：原按钮 3，使机械臂回 HOME1，并在车身静止时完成陀螺仪零偏采样。H7 与屏幕连接后会重绘该键的中文标签。

通信约定：
- UART8，115200，8N1。
- H7 PE1(TX) 接屏幕 RX；H7 PE0(RX) 接屏幕 TX；共地。
- 小屏 sys0=732024，原大屏 sys0=732048；H7 自动选择对应布局。
- sys1 为更新序号回执，字库 ID 0 为 Telemetry24。
- 按钮使用 page0 的控件 ID 1、2、3，仅弹起时发送 65 00 ID 00 FF FF FF。

H7 部分：
- 已修改 App/hmi.c 和 App/hmi.h，保持原大屏兼容。
- Debug 编译通过，镜像 76144 字节。
- C_H7_dual_screen.bin 是生成的 H7 固件，裸 bin 加载地址 0x08000000。
- 可调试 ELF 位于 D:\Cubemx projects\C\build\Debug\C.elf。
- 按用户要求，H7 本次未烧录。需烧录后再接小屏进行整机联调。
- 当前小屏已恢复 -- / H7 WAIT 等待界面，不保留测试数据。

验证记录：
- USART HMI 编译：0 错误、0 警告。
- 模拟器显示通过：-500.00、+499.98、-0.02、2147483647、DRIVE FAULT 均无裁切。
- 模拟器实际按下/弹起三个热点，分别收到 65 00 01/02/03 00 FF FF FF。
- 实机通过：工程标识、115200 通信、五条绘图指令、更新回执、按钮 ID 和触摸区域。
- 实机日志：hardware-verification.txt。物理触摸及 H7 整机运行留待接板验证。
- 本机 C 测试覆盖两种布局、绘图范围、角速度极值、10 位序号、按键、超时和重连。

复验（在 D:\Cubemx projects\C 中执行）：
  python tools\h7_usb.py build
  gcc -std=c11 -Wall -Wextra -Werror -Itools/tests/hmi -IApp -ICore/Inc tools/tests/hmi/test_hmi.c -o output/hmi-small/test_hmi.exe
  output\hmi-small\test_hmi.exe
  python tools\verify_small_hmi.py --port COM12
最后一项用于屏幕仅连接电脑 USB 串口的情况，结束会恢复 H7 WAIT。
背景和启动脚本可由 tools\hmi_small_assets.py 重新生成；HMI 控件仍在编辑器中编辑。
