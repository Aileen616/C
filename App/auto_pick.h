#ifndef AUTO_PICK_H
#define AUTO_PICK_H

#include "k230.h"

#include <stdbool.h>
#include <stdint.h>

typedef enum { PICK_RIGHT, PICK_LEFT } PickSide;
typedef enum { READY_AT_HOME1, READY_AT_HOME2, FINAL_DROP_HOME1 } PickFinish;

/* side 指物块位于车身哪一侧。两侧共用视觉对中、夹取和放框流程。 */
void AutoPick_Start(PickSide side, PickFinish finish, K230PickMode vision);
/* 第五块已放入车载物框，左转完成且回到 HOME1 后才调用。 */
void AutoPick_StartFramePlacement(void);
bool AutoPick_AligningFrame(void);
void AutoPick_PrepareVision(K230PickMode vision);
/* 由已更新陀螺仪和编码器的底盘控制周期调用。 */
void AutoPick_Process(uint32_t elapsed_ms);
void AutoPick_Cancel(void);
bool AutoPick_Active(void);
/* 从夹紧稳定后的抬升持续到放框并完成指定结束姿态。此间底盘由路线控制。 */
bool AutoPick_Placing(void);
/* 放框并完成指定结束姿态的指令及稳定等待。 */
bool AutoPick_Completed(void);
/* 屏幕调试使用与抓取判定相同的帧时限、当前观测阶段和连续入框计数。 */
bool AutoPick_Observing(void);
unsigned AutoPick_StableFrames(void);
/* 下臂至放框结束，可回看本次允许夹取的最后一帧偏差。 */
bool AutoPick_LastAlignment(int16_t *du, int16_t *dv);
#define AUTO_PICK_READY_FRAMES 5U
#define AUTO_PICK_FRESH_MS 450U
#define FRAME_READY_FRAMES 3U
#define FRAME_FRESH_MS 320U
const char *AutoPick_Status(void);
/* 只有视觉搜索失败且机械臂仍在观察姿态时才允许底盘自动回位。 */
bool AutoPick_CanReturn(void);
int AutoPick_FormatTrace(char *out, unsigned size, uint32_t now);

#endif
