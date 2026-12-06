#ifndef K230_H
#define K230_H

#include <stdint.h>
#include <stdbool.h>

typedef enum {
    K230_NO_TARGET,    /* 启动、N、坏帧、串口错误或消息已过期 */
    K230_EMPTY,        /* 有效的 E1 空场报告 */
    K230_TARGET,       /* 旧平面标定模式的 A1 毫米坐标 */
    K230_PICK_PIXEL,   /* 示教模式 P1，完整目标的像素偏差 */
    K230_OCCLUDED      /* O2 可见部分给出移车方向，兼容旧 O1 前移报告。 */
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
    uint8_t color, inside;
    int16_t du, dv;    /* 当前质心减去示教质心，单位像素 */
    char uncover;     /* O2 的 F/B/L/R 以右侧姿态为基准，由 H7 按当前抓取侧转换。 */
} K230PickPixel;

void K230_Init(void);
void K230_Process(void);
/* 仅在停车观察和对准阶段开启视觉，结束时立即通知 K230 待机。 */
typedef enum { K230_PICK_OFF, K230_PICK_STANDARD, K230_PICK_FIFTH } K230PickMode;
void K230_SetPickMode(K230PickMode mode);
/* 当前识别阶段最近一条是否为新鲜的 P1、O1、O2 或空画面 N。 */
bool K230_HasRecentPickReport(uint32_t max_age_ms);
void K230_ReceiveIRQ(void);
/* 主循环读取，只有返回 K230_TARGET 时才写入 out。允许传空指针查询状态。 */
K230State K230_GetLatest(K230Target *out);
/* 完整和遮挡报告均返回时间戳、序号和颜色。仅 P1 有可用于对准的位置。 */
K230State K230_GetPickObservation(K230PickPixel *out);

#endif
