#ifndef STATION_ROUTE_H
#define STATION_ROUTE_H

#include <stdbool.h>

typedef enum { STATION_FIRST = 1, STATION_SECOND = 2, STATION_FIFTH = 5 } StationTarget;

/* 屏键1与 first 命令在 PickDebug 重复模式中从手摆第一停车点开始，默认左移找右三灯。
 * 视觉失败后回到手摆位。关闭 H7_PICK_REPEAT 则要求从第一站横线起步。
 * 前四站按右、左、右、左取块并放框，第四块放好后机械臂回 HOME2。
 * 第五站停稳就右转 90°，车转稳且 HOME2 到位后才对中抓取，在 85° 松爪后待机。
 * full 从线路起点出发。third 为纯底盘试跑：从八灯横线出发，到第二条新横线停车。
 * 屏键2同时停止底盘与机械臂，键3原地实抓放框。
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
