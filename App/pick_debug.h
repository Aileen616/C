#ifndef PICK_DEBUG_H
#define PICK_DEBUG_H

/* 两种尺寸的车载屏共用五行。所有数值来自当前 H7，不需要重做屏幕工程。 */
typedef struct {
    char clock[28], camera[28], offset[32], centered[24];
    const char *stage;
} PickDebugScreen;

void PickDebug_ReadScreen(PickDebugScreen *screen);

#endif
