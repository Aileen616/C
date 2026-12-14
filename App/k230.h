#ifndef K230_H
#define K230_H

#include <stdint.h>
#include <stdbool.h>

typedef enum {
    K230_NO_TARGET,    /* 启动、N、坏帧、串口错误或消息已过期 */
    K230_EMPTY,        /* 有效的 E1 空场报告 */
    K230_TARGET,       /* 旧平面标定模式的 A1 毫米坐标 */
    K230_PICK_PIXEL,   /* 示教模式 P1，完整目标的像素偏差 */
    K230_OCCLUDED,     /* O2 可见部分给出移车方向，兼容旧 O1 前移报告。 */
    K230_DROP_PIXEL,   /* D1 完整框中心 */
    K230_DROP_PARTIAL, /* D2 车体方向或 D3 图像缺边 */
    K230_DROP_GEOMETRY /* D4 带本次停车采图标记的几何测量 */
} K230State;

typedef struct {
    uint32_t received_ms;
    uint8_t color;                 /* 与视觉脚本一致，编号 1 到 5 */
    uint16_t u_tenth_px, v_tenth_px;
    int16_t x_tenth_mm, y_tenth_mm; /* 例如 -125 表示 -12.5 mm */
} K230Target;

typedef struct {
    uint32_t received_ms;
    uint16_t sequence;
    uint8_t color, inside; /* 单类 YOLO 取块报告以 0 表示未测颜色。 */
    int16_t du, dv;    /* 当前质心减去示教质心，单位像素 */
    char uncover;     /* O2 的 F/B/L/R 以右侧姿态为基准，由 H7 按当前抓取侧转换。 */
} K230PickPixel;

typedef struct {
    uint16_t u, v;
} K230DropPixel;

typedef struct {
    char direction; /* HOME1 车体方向 F/B/L/R */
    bool clipped;
    uint8_t visible_percent;
    char image_edge; /* D3 图像缺边 T/B/L/R；D2 时为零 */
} K230DropGuide;

typedef struct {
    uint32_t received_ms;
    uint16_t sequence, u;
    char edge; /* F 全框，T/B/L/R 出画边，S 下沿窄条。只有 B 能触发抓框。 */
    uint8_t visible_percent;
} K230DropAlignment;

void K230_Init(void);
void K230_Process(void);
/* 第五块结束视觉对中即开始扫框，回 HOME1 后切换到车体方向提示。 */
typedef enum { K230_PICK_OFF, K230_PICK_STANDARD, K230_PICK_FIFTH, K230_PICK_DROP, K230_DROP_HOME1,
               K230_DROP_SCAN, K230_DROP_ALIGN } K230PickMode;
void K230_SetPickMode(K230PickMode mode);
/* 停止位置上报，只在相机屏保留红框预览和终点状态。 */
void K230_ShowDropStatus(const char *message);
/* 取块和终点对准时，仅接受相机收到本次就位标记之后采集的帧。 */
void K230_BeginPickFrames(void);
bool K230_InDropMode(void);
/* 当前识别阶段最近一条是否为新鲜的 P1、O1、O2 或空画面 N。 */
bool K230_HasRecentPickReport(uint32_t max_age_ms);
void K230_ReceiveIRQ(void);
/* 主循环读取，只有返回 K230_TARGET 时才写入 out。允许传空指针查询状态。 */
K230State K230_GetLatest(K230Target *out);
/* 完整和遮挡报告均返回时间戳、序号和颜色。仅 P1 有可用于对准的位置。 */
K230State K230_GetPickObservation(K230PickPixel *out);
/* 只能在存放区模式读取红框中心，绝不作为抓取像素偏差使用。 */
bool K230_GetDropObservation(K230DropPixel *out);
bool K230_GetDropGuide(K230DropGuide *out);
bool K230_GetDropAlignment(K230DropAlignment *out);

#endif
