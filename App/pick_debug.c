#include "pick_debug.h"
#include "auto_pick.h"
#include "k230.h"
#include "station_route.h"
#include "main.h"
#include <stdio.h>

void PickDebug_ReadScreen(PickDebugScreen *screen)
{
    K230PickPixel pixel = {0};
    bool observing = AutoPick_Observing();
    K230State view = observing ? K230_GetPickObservation(&pixel) : K230_NO_TARGET;
    K230DropPixel drop;
    bool dropping = K230_InDropMode();
    bool drop_visible = dropping && K230_GetDropObservation(&drop);
    const char *camera = "STANDBY";
    bool fresh = observing && K230_HasRecentPickReport(AUTO_PICK_FRESH_MS);
    bool aligned = (AutoPick_Active() || !StationRoute_Active()) && AutoPick_LastAlignment(&pixel.du, &pixel.dv);
    /* 编号顺序与 K230 的 COLOR_PROFILES 一致。 */
    static const char *const colors[] = {"BLOCK", "PURPLE", "YELLOW", "BLUE", "GREEN", "PINK"};
    if (observing) {
        if (!fresh) camera = "NO LINK";
        else if (view == K230_PICK_PIXEL && pixel.color < sizeof(colors)/sizeof(colors[0])) camera = colors[pixel.color];
        else if (view == K230_OCCLUDED) camera = pixel.color ? "PARTIAL" : "MULTIPLE";
        else camera = "NO BLOCK";
    } else if (dropping) camera = drop_visible ? "DROP FRAME" : "WAIT FRAME";
#ifdef H7_FIFTH_PICK_DEBUG
    snprintf(screen->clock, sizeof(screen->clock), "STATION 5 TEST");
#else
    snprintf(screen->clock, sizeof(screen->clock), "PICK TEST  %lu MHz",
             (unsigned long)(SystemCoreClock / 1000000U));
#endif
    snprintf(screen->camera, sizeof(screen->camera), "K230  %s", camera);
    if (fresh && view == K230_PICK_PIXEL)
        snprintf(screen->offset, sizeof(screen->offset), "U %+d   V %+d px", (int)pixel.du, (int)pixel.dv);
    else if (drop_visible)
        snprintf(screen->offset, sizeof(screen->offset), "DROP U %u V %u", (unsigned)drop.u, (unsigned)drop.v);
    else if (aligned)
        snprintf(screen->offset, sizeof(screen->offset), "LAST U %+d  V %+d px", (int)pixel.du, (int)pixel.dv);
    else
        snprintf(screen->offset, sizeof(screen->offset), "U --   V -- px");
    if (AutoPick_Placing())
        snprintf(screen->centered, sizeof(screen->centered), "ARM  %s", AutoPick_Status());
    else if (observing || aligned)
        snprintf(screen->centered, sizeof(screen->centered), "CENTER  %u/%u", AutoPick_StableFrames(), AUTO_PICK_READY_FRAMES);
    else
        snprintf(screen->centered, sizeof(screen->centered), "CENTER  --");
    screen->stage = StationRoute_Status();
}
