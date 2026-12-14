#ifndef STATION_ROUTE_H
#define STATION_ROUTE_H

#include <stdbool.h>

typedef enum { STATION_FIRST = 1, STATION_SECOND = 2, STATION_FIFTH = 5 } StationTarget;

/* 默认屏键1与 first 命令从线路起点的窄线发车，第一条停车横线为第一站。
 * 手动启用 H7_PICK_REPEAT 时，这两个入口才从手摆第一停车点开始重复测试。
 * 前四站按右、左、右、左取块并放框，第四块放好后机械臂回 HOME2。
 * 第五站右转 90° 并在 HOME2 对中抓取。夹稳后底盘左转 90°，同时机械臂抬升、转到 85° 放块并回 HOME1。
 * 第五块对中完成即识别红框。左转停稳且回到 HOME1 后对中下沿出画的红框，搬运整框后松爪。
 * full 从线路起点出发。third 为纯底盘试跑：从八灯横线出发，到第二条新横线停车。
 * 屏键3使机械臂回 HOME1 并静止采样陀螺仪；完成后键1发车，键2取消。
 */
void StationRoute_RequestUsbStart(StationTarget target);
void StationRoute_Cancel(void);
void StationRoute_Process(void);
bool StationRoute_Active(void);
bool StationRoute_Grabbing(void);
unsigned StationRoute_StateId(void);
unsigned StationRoute_StationsSeen(void);
StationTarget StationRoute_Target(void);
const char *StationRoute_Status(void);
int StationRoute_FormatPickTravel(char *out, unsigned size);

#endif
