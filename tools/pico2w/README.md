# Pico 2 W 无线烧录与遥测

工程配置为 STM32H743VGT6；本次实机读到设备 ID `0x450`、Flash 容量寄存器为 2048 KiB，与资料标注的 1024 KiB 不同。程序仍只使用前 512 KiB。电脑和 Pico 2 W 连接同一个 2.4 GHz 热点，Pico 通过 USART3 连接 H7，后续不需要香橙派。Pico 是运行桥接固件的微控制器；H7 程序仍在电脑编译。

## 已配置的设备

- Pico：RP2350 A2，USB 序列号 `777830A6E36BAD15`，已恢复 MicroPython 1.29.0 无线版本，当前串口 `COM14`。
- 网络模式：STA，和电脑连接同一热点。配置时地址为 `10.210.140.52`，TCP 端口 `6333`。DHCP 地址可能变化。
- 本机配置：`build/pico2w/client.json`，包含地址、热点凭据和访问令牌；已位于忽略的 build 目录内，不要分享此文件。Pico 上对应 `config.py`。
- Pico 原固件备份：`build/pico2w/original-swd-capture.uf2`，为原 `swd_capture` 的完整 4 MiB Flash 备份。
- H7 修改前源码备份：`build/pico2w/h7-before-20261201-081204.zip`。
- H7 实机原程序备份：`build/pico2w/h7-original-flash.dfu` 和 `.bin`；USB 写入与独立读回结果：`build/pico2w/flash-verification.json`。

## 四线接线，不需要接 BOOT0

Pico 物理脚号按官方板图，USB 接口朝上看。H1/H2/H3 按本机 H7 原理图标号，不能把 MCU 芯片脚号当作排针脚号。

| Pico 2 W | Pico 物理脚 | H7 信号 | H7 排针 | 用途 |
| --- | --- | --- | --- | --- |
| GP12 / UART0 TX | 16 | PB11 / USART3 RX | H2-11 | Pico → H7 |
| GP1 / UART0 RX | 2 | PB10 / USART3 TX | H2-14 | H7 → Pico |
| GND | 3 | GND | H2-1 或 H2-2 | 共地 |
| GP3 | 5 | RST / NRST | H1-7 | 烧录完成后复位；GPIO 只拉低，释放时为输入 |

**本块 Pico 的发送引脚已由 GP0 改为 GP12。** 实机排查时，发送线在 H7 端断开后，GP0 输出低仍读回高电平，PIO 检测不到 UART 发送的低脉冲；同一 UART 改到 GP12 后脉冲正常，并成功读取 H7 Bootloader 信息。GP0 的具体硬件原因尚未确定，当前留空不用。

**无需增加外部电阻。** STM32H743 的 NRST 有永久内部上拉（30–50kΩ）；原理图 H1-7 与 MCU NRST 之间已有 R2=1kΩ，NRST 有 C22=1µF。Pico GP3 仅在复位时输出低电平，释放时关闭输出、内部上下拉及输入缓冲。关闭输入缓冲对应 RP2350 A2 的 E9 勘误，使用的是 RP2350 官方寄存器定义。复位低电平保持 60ms，释放后等待 300ms，给现有复位电容充电留出时间；不要把 RST 接到 5V，也不要用推挽高电平强行顶住复位线。

两块板各自供电，连信号线并共地。**不要用 Pico 的 3.3V 输出给 H7 供电。** H7 可使用 USB 5V 或板上 5V 输入；板资料建议 5V 输入，并要求直接输入 3.3V 的电源供电能力达到 400mA 以上。全部 GPIO 信号为 3.3V 电平，Pico GPIO 不接 5V。不要把两块板的 3.3V 稳压输出直接相连。当前两块板均用电脑 USB 供电；调整软件进入 ROM 的时序后，已在这个连接状态下完成无线烧录与读回验证。

BOOT0 的默认方案是**软件进入系统 ROM**：H7 收到 `H7-ENTER-DFU\n` 后停车，设置 RTC 备份标志并系统复位，启动早期跳入系统 ROM，再由 Pico 通过 USART3 烧录。Pico 在命令发送完成后等待 200ms，再切到 115200 8E1 发送同步字节；本机实测原 350ms 延迟会让 USB DFU 抢先，100/120ms 又太早。因此四线方案的自动升级要求 H7 先运行本版程序。首次烧录或应用损坏时，需要手动进入 Bootloader 或使用原下载器。

可选第五根线：GP2（物理 4 脚）经 1kΩ 接 H7 BOOT 按键的 **BOOT0 端**（不是 3.3V 端），用于 `--entry pins` 自动恢复。原理图 BOOT0 有 R4=10kΩ 下拉，未引出到 H2/H3；四线方案不用焊这根线。

Pico 自带 SWD 焊盘用于调试 Pico 本身，本方案不使用这些焊盘连接 H7。H7 的 PA13/PA14 保留给原 SWD 下载器。

## 首次给 H7 烧入程序

在工程根目录执行：

```powershell
python tools/h7_pico.py build
```

生成 `build/Debug/C.elf` 和 `build/Debug/C.bin`，链接起始地址 `0x08000000`。

任选一种首次烧录方式：

1. 使用已有 DAPLink / ST-Link 将 `C.elf` 烧入 H7；随后就能通过下面的普通 `flash` 命令无线升级。
2. 接好四根线，H7 正常供电，**按住 H7 的 BOOT 键**并执行：

```powershell
python tools/h7_pico.py flash --entry button --bin build/Debug/C.bin
```

Pico 接收完镜像后会通过 GP3 拉低并释放 H7 的 RST，在 BOOT0=1 时进入系统 ROM。看到 `"stage": "erase"` 时**松开 BOOT 键**，避免最后复位时仍进入 ROM。不要按 Pico 的 BOOTSEL 键。

也可以手动按住 H7 BOOT、点按 H7 RESET、松开 BOOT，使 H7 先进入 ROM，然后用 `--entry manual`。手动进入串口 Bootloader 时，应断开 H7 USB 数据连接，避免等待电脑执行命令期间 ROM 先选择 USB DFU；H7 保持独立供电。Pico 的 USB 可以保留。日常默认软件升级已在两块板均接电脑 USB 的状态下验证通过。

## 日常使用

```powershell
# 仅确认 Pico 在线，不表示 H7 已连接
python tools/h7_pico.py status

# 从已运行本版程序的 H7 读取 ROM ID/Flash 容量，然后复位回应用
python tools/h7_pico.py probe

# 在电脑编译，然后上传、烧录、逐块读回验证、复位运行
python tools/h7_pico.py flash

# 保存 30 秒遥测
python tools/h7_pico.py capture --seconds 30

# 通过复位线让 H7 重启
python tools/h7_pico.py reset
```

地址变化时给命令增加 `--host 新地址`，或更新本机 `client.json` 中的 `host`。USB 控制台启动信息会打印当前地址。电脑保持原来的网络连接；本次已实测该热点允许电脑访问 Pico。

采集结果保存在 `build/telemetry/`：`.csv` 包含 17 列循迹、角速度、编码器和 PWM 数据；同名 `.log` 保存包含站点及路线状态的全部原始遥测行。没有任何 H7 数据时命令返回失败，不能将“Pico 在线”当作“数据链路已通”。

原路线控制命令也保留：`command --command stop|first|third|full`。后面三个命令会让小车启动相应路线，只在场地准备好时使用。调试本次没有发送运行路线命令。

## 实现与限制

- 正常运行：USART3 PB10/PB11，230400、8N1；中断收发，约每 20ms 输出一组遥测。发送忙时丢弃整组遥测，避免阻塞控制循环；此接口不是无损高速采样记录器。
- 烧录：115200、8E1，ST ROM 的 AN3155 协议。镜像完整上传到 Pico Flash 并验证 SHA256、大小和向量表后，才访问 H7。
- 只接受设备 ID `0x450` 且 Flash 容量为 1024 或 2048 KiB 的目标；镜像上限仍为链接脚本指定的首个 512 KiB。仅擦除镜像覆盖的 128 KiB 扇区，按 32 字节对齐、最多 256 字节写入，并读回比较。
- 擦除后若客户端掉线，Pico 继续本次烧录和验证；写入或校验失败时不自动启动未完整的应用。Pico 自己掉电或 H7 掉电仍会中断更新，四线恢复需要手动 BOOT。
- 不自动修改选项字节、不解除读写保护。BOOT 引脚模式要求 H7 选项字节保持可从系统 ROM 启动的配置。
- 当前默认 H7 构建使用 USART3，旧 USB CDC 相关源码留存但不参与本次通信；旧香橙派脚本保留。`UsbDebug_*` 为兼容已有控制逻辑而保留的函数名。
- 修改前工程缺 UART7/UART8 配置，已从桌面 `H7小车_五站循迹提速版_20261128.zip` 恢复对应串口：UART7 PE7/PE8、UART8 PE0/PE1，保持 115200、8N1。当前 APB2 分频保持本次工作前的设置。
- `pico_link.c` 自行初始化 USART3 并拥有 `USART3_IRQHandler`。CubeMX 里已记录引脚与串口参数；重新生成时不要再生成一个同名 USART3 中断函数，且需要重新编译检查。

## 重新部署 Pico 脚本

如果 Pico 当前运行临时 debugprobe，先按住 Pico BOOTSEL 插入 USB，通过 picotool 恢复 `build/pico2w/wireless-bridge-backup.uf2`（完整备份，包含本机配置），再部署最新脚本。Pico 已运行 MicroPython 时，通常只需要：

```powershell
python -m pip install mpremote
python tools/pico2w/deploy.py --port COM14
```

脚本读取已有 `client.json`，将本目录的 `main.py`、`stm32rom.py` 和生成的 `config.py` 写入 Pico。串口号以 Windows 实际枚举为准。修改热点可在本机配置里设置 `mode=sta`、`sta_ssid`、`sta_password`，再部署。网络不可用时 Pico 会等待重连。保留 AP 模式代码用于离线用途，本次最终验证的是 STA 模式。

## 本次验证记录

- H7 Debug 构建成功，镜像为 53,544 字节。
- 5 项主机 ROM 协议测试通过：目标识别、向量/范围拒绝、末块填充及读回、NACK 中止、禁止越界写入。
- Pico 实机：已安装固件，已连入同一热点，TCP 状态查询通过；认证错误、SHA256 错误、无效向量、上传中断均被拒绝。
- Pico 实机：未连接 H7 时 ROM 探测明确超时；采集服务可以运行并关闭，接收字节为 0。
- 初期串口 ROM 同步未获得应答；这些失败发生于擦除前。随后尝试 Pico 官方 debugprobe，经 SWD 仍未读取到 H7 的调试端口 ID。
- 2026-12-01：H7 接电脑 USB 后枚举为 COM15；收到原工程遥测，并通过升级命令进入 DFU。Windows 使用 STTub30 旧驱动，CubeProgrammer 无法枚举；使用电脑已有的 ST DfuSeCommand v1.4.0 完成原程序备份、写入与校验，无需变更驱动。
- USB DFU 写入 `C.bin` 53,544 字节至 `0x08000000`，ST 工具报告 `Upgrade successful`、`Verify successful`。随后独立读回，逐字节一致，SHA256 为 `903a1645e6f10375271952cd614fb57804368da137c38768b81ca96fd2a44020`；首个 128 KiB 扇区之外的读取内容与备份完全一致。
- 恢复无线网关后，新应用正常启动，3 秒无线回传 149 帧有效遥测；无线复位后运行计时重新开始。用户不要求外设功能测试，当前数据仅用于确认应用运行和通信。
- GP0 发送异常，改接 GP12 后成功进入串口 ROM，读取到芯片 ID `0x450` 和容量寄存器 2048 KiB。已据此兼容 1/2 MiB 容量，保持 512 KiB 写入限制；相关接受/拒绝测试通过。
- H7 连接电脑 USB 时，原 350ms 等待曾造成 ROM 选择 USB DFU。只读测试中，150/200/250ms 延迟均成功，最终选择 200ms；通过 Wi-Fi 连续 3 次完成 ROM 识别及复位。
- **无线烧录已通过**：在两块板均由电脑 USB 供电的情况下，经 Wi-Fi 上传到 Pico，再用 USART3 写入 H7；53,544 字节全部逐块读回比较通过，SHA256 与上述 USB 固件一致，完成后自动复位。日志为 `build/pico2w/wireless-flash.log`，记录包含 `stage=complete` 和 `reset_sent=true`。
- 无线烧录后应用正常启动，3 秒收到 150 帧有效遥测；Pico 状态为 `idle`，无错误。结果文件为 `build/telemetry/20261201-092019-485681-pico.csv` 和同名 `.log`。这确认程序运行与通信，不代表未连接的外设已经验证。

## 2026-12-02 链路复验

电脑与 Pico 使用同一热点，Pico 地址 `10.210.140.52`。本次 Windows 未枚举出 Pico 或 STM32 的 USB 数据设备；测试仅调用 Wi-Fi 客户端，未使用 USB 串口或 DFU 工具。供电来源未做物理确认。

### 无线烧录

使用上次已验证的 `C.bin`（53,544 字节，SHA256 同上），完成目标识别、擦除、写入、全部逐块读回比较和自动复位。芯片 ID `0x450`，ROM `0x31`，Flash 容量 2048 KiB；返回 `stage=complete`、`reset_sent=true`。

### 数据回传

烧录前 3 秒收到 149 帧；烧录并复位后 15 秒收到 748 帧。后一次采集的 H7 时间戳从 1860ms 到 16800ms，相邻帧间隔全部为 20ms，无格式错误或时间戳间断。最终 Pico 为 `idle`，错误字段为空。这验证程序重启和通信链路，不涉及外设测量准确性。

完整结果与烧录日志保存在 `build/pico2w/verification-20261202-000135/`；数据文件为 `build/telemetry/20261202-000156-537581-pico.csv` 和同名 `.log`。

## 第五站原位抓放单测

`FifthPickDebug` 单独生成在 `build/FifthPickDebug/`。将车摆在第五停车点横线上，车头沿从第四站驶来的方向，夹爪张开。冷启动且没有上一次舵机参考角时，先将机械臂托在 HOME2 附近。

用 `python tools/h7_pico.py flash --preset FifthPickDebug` 烧录后，等循迹模块读到横线，再按屏幕“开始”或用 `command --command first` 启动一次。单测静止校正 IMU 并确认停车，随后原地右转 90°，同时准备 HOME2。车转稳且机械臂到位后，才开始视觉对中、抓取和 85° 放框。屏幕停止键和 Pico 的 `stop` 命令都可中止。完整路线使用原来的 `PickDebug` 镜像。

移动前开始采集可在原始 `.log` 中对照 `H7V1` 的像素误差和 `H7T1` 的编码器、PWM。单测遇到底盘输出故障还会循环回传 `H7W1`，直到下一次开始或复位。每帧依次为采样毫秒、首先触发保护的轮位（或 OUTPUT），以及左后、右前、左前、右后四组数据。每组依次为目标轮速（mm/s）、实际电气 PWM（千分比）、原始编码器计数。按采样时间去重可查看故障前约一秒。

## 依据

- [Raspberry Pi Pico 2 W 官方数据手册](https://datasheets.raspberrypi.com/picow/pico-2-w-datasheet.pdf)：GPIO、UART、电源和 Wi-Fi。
- [ST AN2606](https://www.st.com/resource/en/application_note/an2606-introduction-to-system-memory-boot-mode-on-stm32-mcus-stmicroelectronics.pdf)：STM32H74xxx/75xxx 的系统 ROM、USART3 PB10/PB11 与 8E1。
- [ST AN3155](https://www.st.com/content/ccc/resource/technical/document/application_note/51/5f/03/1e/bd/9b/45/be/CD00264342.pdf/files/CD00264342.pdf/jcr:content/translations/en.CD00264342.pdf)：命令、校验、擦写及读回协议。
- [MicroPython Pico 2 W 固件](https://micropython.org/download/RPI_PICO2_W/)。
- [STM32H743 数据手册，NRST 特性](https://www.st.com/resource/en/datasheet/stm32h743vg.pdf#page=144)：NRST 永久内部上拉。
- [RP2350 数据手册](https://datasheets.raspberrypi.com/rp2350/rp2350-datasheet.pdf)：E9 勘误与 GPIO 输入缓冲。
- [Pico SDK 的 RP2350 PADS 寄存器](https://github.com/raspberrypi/pico-sdk/blob/master/src/rp2350/hardware_regs/include/hardware/regs/pads_bank0.h)：GPIO3 Pad 的 IE、PUE、PDE 位。
- 本机 H7 原理图：`E:/stm32h743vgt6/1778555639203368 (1).pdf`，第 1 页的 H1/H2/H3、BOOT0 与复位电路。
