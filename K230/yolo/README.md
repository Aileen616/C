# K230 方块检测训练方案

使用电脑微调 YOLOv8n，训练一个 `block_top` 类。模型输出真实方块顶面的位置，K230 使用 AI2D 预处理和 KPU 推理。第五站去掉白纸后的空标记、红色放置框以及红底与方块同框，是评估能否用于自动抓取的重点。模型权重按 `.pt → .onnx → .kmodel` 转换。[亚博 K230 自训练教程](https://admin.yahboom.com/study/K230) · [嘉楠 CanMV v1.4 YOLOv8n 检测例程](https://www.kendryte.com/k230_canmv/zh/v1.4/example/ai/yolov8n_detection.html) · [嘉楠 CanMV 模型转换指南](https://www.kendryte.com/k230_canmv/zh/v1.4/ai_dev_doc.html)

## 抓放流程与终点红框引导

H7 使用 `PickDebug` 预设。按屏幕“初始化”使机械臂回 HOME1，并保持小车静止完成陀螺仪零偏采样。将循迹探头对准起点窄黑线，显示 READY 后按“开始”即发车，到第一条停车横线抓取，随后继续完成五站。下表列出 K230 上电运行需要的工程文件。先放入 `H7PICK` 中的依赖，再写入开机入口。

| 工程文件（相对 K230 目录） | K230 SD 卡路径 |
| --- | --- |
| `h7_pick_preview.py` | `/sdcard/H7PICK/h7_pick_preview.py` |
| `yolo/pick_drop_vision.py` | `/sdcard/H7PICK/pick_drop_vision.py` |
| `yolo/models/block_top_st5.kmodel` | `/sdcard/H7PICK/block_top_st5.kmodel` |
| `yolo/models/drop_zone.kmodel` | `/sdcard/H7PICK/drop_zone.kmodel` |
| `yolo/models/drop_visibility.kmodel` | `/sdcard/H7PICK/drop_visibility.kmodel` |
| `main.py` | `/sdcard/main.py` |

`models/block_top_st5.kmodel` 是六色取块模型，沿用车载文件名。粉、红、黄、绿、蓝、橙六种物块共用一个顶面类别。取块参考点、搜索范围和串口编码由 `h7_pick_preview.py` 提供，推理由 `pick_drop_vision.py` 调用 KPU 完成。

K230 上电先预览 HOME1 红框，方便手摆终点测试。v2.3 停在终点并持续发送 `V2` 时，相机重启后也可在 LCD 查看方向，串口仍只回传完整中心或 `N`。H7 第一次发取块指令后切到物块模型和橙色对准窗口，停止取块时恢复原取块预览。

| H7 指令 | 工作阶段 | 视觉报告 |
| --- | --- | --- |
| `V0` 或续约超时 | 本地预览 | 无位置报告 |
| `V1` / `V5` | 普通站或第五站取块 | `P1` 物块偏差，`O2` 遮挡提示 |
| `V2` | 前四站抬升后的放置过程 | `D1` 完整红框中心 |
| `V4` | 第五块对准后，下臂、夹取和放块期间 | `D1` 完整中心，`D3,序号,T/B/L/R` 图像缺边，`N` 等待 |
| `V3` | 第五站放好物块并回到 HOME1 | `D1` 完整红框中心，`D2` 半框移车提示，`N` 等待 |

第五块连续五帧对准后，H7 在下臂前发 `V4`，K230 随即加载终点模型，持续上报完整中心或画面缺边。夹爪夹稳后，底盘左转 90°，同时机械臂抬升、转到 85° 放块并回 HOME1。HOME1 到位并稳定后即发 `V3`，同一个红框模型继续工作，半框提示切换到车体方向。左转停稳且机械臂完成后，路线结束。

`drop_visibility.kmodel` 包含完整、缺上边、缺下边、缺左边、缺右边五类。检测框覆盖可见部分，程序在预测区域附近检查红带，再用连续三帧确认。完整框显示 `FULL (u, v)`。半框显示 `MOVE`（出画）或 `TRY`（画面内遮挡），并显示按 HOME1 投影高宽比估算的可见比例。此比例用于比较同一视角下的变化。

| HOME1 缺失的图像边 | 车身方向 |
| --- | --- |
| 上 | 右移 RIGHT |
| 下 | 左移 LEFT |
| 左 | 前进 FORWARD |
| 右 | 后退 BACK |

`D2,序号,方向,C或O,百分比*CRC` 中，方向为 `F/B/L/R`，`C` 表示出画，`O` 表示试探遮挡。同一遮挡边的估算可见比例从峰值下降超过 12 个百分点时，提示反向试探。完整中心沿用 `D1,序号,u,v*CRC`。同时缺多条边或证据不足时会等待新画面。

复训入口为 `train_drop_visibility.py`。在已有采集及 v2.3 权重的工程根目录运行 `python K230/yolo/train_drop_visibility.py build/k230-yolo`。完整框实拍 A 组生成训练变体，B 组生成验证变体；裁边和遮挡合成时保留约 44% 至 90% 的目标。当前 HOME1 实拍另作测试。模型以 320×320 微调 36 轮，再通过 `compile_kmodel.py` 和 nncase 2.9.0 量化。仅有一条无端点的孤立红线时，方向仍可能无法判断。

## 第五站实拍部署

2026 年 12 月 9 日，在第五停车点右转后通过 K230 的 USB 预览采集 4 组无叠加画面。方块初始摆法和初始空位加入训练，第二种摆法与再次取走方块的画面留给验证。合并历史数据后为 47 张训练图和 23 张验证图。为对齐板端预处理，将 `640 × 480` 原图放在 `640 × 640` 输入的左上角，下边以 RGB 128 填充。随后以 `320 × 320` 微调 35 轮。

可在 `build/k230-yolo/st5-data/live-manifest.json` 查看入选帧，在 `build/k230-yolo/runs/st5-320/` 查看训练输出与板端日志。使用板上确认的 `nncase 2.9.0` 和 17 张校准图生成 `block_top_st5.kmodel`，通过 CanMV USB 传输到 `/sdcard/H7PICK/` 并核对 SHA-256。CanMV IDE 可运行同目录下的 `yolo_preview.py` 查看画框。预览模式仅运行视觉检测，自动抓取接入仍以多回合、不同位置的实测结果为准。

第五站固定视角下，K230 在 `0.40` 置信度阈值时对空红标和红色放置框连续 30 帧无检测，有橙色方块时连续 45 帧均输出单个方块框，置信度约 `0.956–0.959`。两种场景的采帧、推理及后处理耗时中位数均为 `34 ms`。这是固定机位的预览验证，抓取窗口需要在车身移动后另行实测。

## 最终存放区红框中心

用 K230 采集两种空框视角，共 24 帧。YOLOv8n 只训练 `drop_zone` 类，标签圈住完整红色外框。主视角与历史背景用于训练，偏转视角整组留作验证。实际用于训练的是 11 张红框和 14 张背景，共训练 40 轮。预览使用最高置信度检测框的中心，坐标原点为 `640 × 480` 图像左上角。

电脑验证阈值为 `0.40`。偏转视角 11 张空框图全部检出，7 张无完整红框图无误报。该视角的人工四角对角线交点约为 `(317.1, 233.5)`，模型中心中位数为 `(319.0, 226.9)`，中心误差中位数 `6.9 px`。本次误差仅代表这组偏转视角。

配套产物位于 `build/k230-yolo/runs/drop-zone-320/`，包括 `center-preview.png`、`center-validation.csv` 和 `weights/drop_zone.kmodel`。量化模型通过电脑端 K230 模拟器运行，偏转视角的示例中心为 `(323.5, 222.4)`。K230 实际加载同一模型后，完整红框实拍样图的中心为 `(313, 232)`，置信度 `0.979`。

[drop_zone_boot.py](drop_zone_boot.py) 可在 HOME1 单独运行相同的终点识别与 LCD 提示，按键仍可进入工厂界面。

## 现有录像试训

`trial_frames.json` 记录 6 段实车录像中手工检查的时间戳和顶面框。`null` 表示该帧中没有可见的方块。训练集有 24 张正样本和 11 张背景图，验证集有 8 张正样本和 5 张背景图。同一录像只进入一个集合。现有样本以粉、绿方块为主，部分有旧预览标记。试训用于验证数据、运行环境和模型流程。场地仍需专门采集完整露出的空红标、无白纸放置框和多颜色同框样本。

首轮在电脑 CPU 上完成 25 个 epoch，权重位于 `build/k230-yolo/runs/trial-320/weights/best.pt`。以 `320 × 320`、置信度 `0.25` 回放保留帧，8 张有块图的最高分框均达到 `IoU ≥ 0.5`，5 张普通背景图中有 2 张产生误框。这批验证帧没有覆盖第五站完整空红标和无白纸放置框，试训权重仅供离线回放。

从 STM32 工程根目录运行以下 PowerShell 命令。数据和训练产物保存在 `build/k230-yolo/`，不进 Git。已有数据集可以直接复用，重新抽帧时给 `--output` 一个新目录。

```powershell
$work = 'build/k230-yolo'
python -m venv "$work/.venv"
$trainPython = "$work/.venv/Scripts/python.exe"
& $trainPython -m pip install torch==2.14.1 torchvision==0.29.1 --index-url https://download.pytorch.org/whl/cu130
& $trainPython -m pip install ultralytics==8.4.230 av==18.1.0
& $trainPython -c 'import torch; print(torch.cuda.is_available()); print(torch.ones(1, device="cuda").item())'

& $trainPython K230/yolo/prepare_trial.py
$env:YOLO_CONFIG_DIR = Join-Path (Get-Location) "$work/config"
& $trainPython -c 'from ultralytics import settings; settings.update({"sync": False})'
if (!(Test-Path "$work/yolov8n.pt")) {
    curl.exe -fL -o "$work/yolov8n.pt" https://github.com/ultralytics/assets/releases/download/v8.4.0/yolov8n.pt
}
$yolo = "$work/.venv/Scripts/yolo.exe"
$runs = Join-Path (Get-Location) "$work/runs"
& $yolo detect train "model=$work/yolov8n.pt" "data=$work/trial-data/data.yaml" `
  "project=$runs" name=trial-320 imgsz=320 epochs=25 batch=8 `
  device=0 workers=0 seed=42 mosaic=0.25 close_mosaic=8 amp=False plots=True
```

如 CUDA 环境还在下载，可在另建的虚拟环境中从默认 PyPI 源安装相同版本的 Windows PyTorch 和 Ultralytics，再用 `device=cpu` 运行同一试训。命令里的 `yolov8n.pt` 是 Ultralytics 提供的预训练权重，已有本地副本可直接传入路径。 [PyTorch 安装](https://pytorch.org/get-started/locally/) · [Ultralytics YOLOv8 模型](https://docs.ultralytics.com/models/yolov8/)

## 实车采集和标注

用 CanMV IDE 直接运行 [capture.py](capture.py)，每次给 `SCENE` 填一个新组名。脚本以 `640 × 480` 拍摄 JPEG，写到 `/sdcard/yolo_capture/<SCENE>/`。把车置于对应停车和夹取观察姿态，再采各距离、偏角和曝光条件。使用摄像头原图，采集脚本不发送抓取指令。 [CanMV Sensor API](https://www.kendryte.com/k230_canmv/zh/v1.4/api/mpp/K230_CanMV_Sensor%E6%A8%A1%E5%9D%97API%E6%89%8B%E5%86%8C.html)

| 场景 | 首轮去重后目标数量 | 拍摄和标注要求 |
| --- | ---: | --- |
| 第五站空位 | 80 张 | 空的 35 mm 红标、完整放置框、半出画红框和两者同框。按远近和转正前后分别拍。全部作为背景。 |
| 第五站有块 | 120 张 | 撤掉白纸，拍有块露红边、方块和放置框同框。覆盖五种实际颜色，优先粉色。远处刚入镜、中段横移和夹取位都要拍。 |
| 前四站有块 | 120 张 | 右、左、右、左观察姿态都要覆盖。改变距离、方块朝向、阴影和照明。 |
| 前四站空位及普通背景 | 80 张 | 空红标、擦痕、黑线、夹爪和反光。轻微遮挡的可辨认方块单独补拍，严重遮挡放入拒绝抓取验收视频。 |

每种条件拍多个独立停车回合。固定画面只挑能代表变化的帧。每个清晰可辨的真实方块只框顶面，边框尽量贴合顶面四角的外接矩形。红底、阴影和侧面留在原图里作为上下文。只有确认画面中无目标才使用空标签。存在方块但无法确定顶面时，从常规训练里剔除该帧并保留给拒绝抓取验收。导出 YOLO 检测格式，类别 `0` 为 `block_top`。 [YOLO 标注格式](https://docs.ultralytics.com/datasets/detect/)

正式数据按独立采集回合约 70/15/15 划分。训练、验证和测试分别覆盖同样的关键场景。相同录像、同一轮中成对拍的空位与有块、相邻近似画面放在同一个集合。测试集另换至少一组光照和停车偏角，只在选定模型和阈值后测一次。

## 正式训练和选型

从官方预训练权重开始。先用 `imgsz=320`、`epochs=80`、`patience=20`、`batch=16`、`seed=42`，按显存缩小批量。增强保留轻微亮度、偏角和位移变化，避免大角度旋转以及改变红色背景含义的重度色相增强。先跑验证集，记录空场景误检、有效目标召回和中心偏差。把真实误检场景补拍后加入下一轮训练集。

用原图坐标评估顶面框中心误差。如果 `320` 在第五站远处漏检或中心不稳，保持同一数据划分，再跑 `416 × 416` 比较。若板端使用更大输入影响更新频率，可保留 320 整帧搜索，再对检测到的方块在原图裁剪区域细定位。选择以实车误抓与对准结果为准，同时记录 mAP50–95 便于比较训练轮次。

## 量化和验收

1. 导出静态 `batch=1` 的 ONNX。按 K230 实际固件的 `nncase_runtime` 版本选编译器，用代表性训练图做 PTQ 校准。校准图覆盖空红标、放置框、所有颜色和几种光照。先比较 `.pt`、ONNX 和 `.kmodel` 在同一批测试图上的置信度和框中心，检查量化后场景结果有无退化。
2. K230 先画框、记日志。第五站用无白纸场地跑至少 30 趟独立空位试验，记录红标和放置框各自的误报数，目标是 **0 条允许 H7 对准的 `P1`**。有块同框至少 30 趟，观察完整顶面时目标召回至少 95%，进入夹取区域后人工标注参考点与模型中心的每轴误差 P95 目标为 `≤7 px`，给现有 `±14 px` 夹取窗口留余量。另测严重遮挡时停车和坐标失效。
3. 记录采帧到输出的延迟和输出间隔，P95 先以 `≤140 ms` 为目标。通过画框回放后重新示教抓取点，再接入 H7，从停稳对准和闭爪开始，逐步测试前四站左右视角和第五站。空位及不确定目标发 `N`，由现有 H7 行为停车。方块靠近且多帧达标后才允许闭爪。

工程核对项为 H7 的 UART4、PD0/PD1、115200。训练、数据采集脚本和试训权重均在视觉侧，`C.ioc` 无对应配置需要同步。
