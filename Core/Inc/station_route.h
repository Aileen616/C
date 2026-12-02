#ifndef STATION_ROUTE_H
#define STATION_ROUTE_H

#include <stdbool.h>

typedef enum { STATION_FIRST = 1, STATION_THIRD = 3, STATION_FIFTH = 5 } StationTarget;

/* 预留1启动五站模拟抓取，预留2停止；USB 也可选择原有的单站、三站试跑。 */
void StationRoute_RequestUsbStart(StationTarget target);
void StationRoute_Cancel(void);
void StationRoute_Process(void);
bool StationRoute_Active(void);
bool StationRoute_Grabbing(void);
unsigned StationRoute_StateId(void);
unsigned StationRoute_StationsSeen(void);
StationTarget StationRoute_Target(void);
const char *StationRoute_Status(void);

#endif
