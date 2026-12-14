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
    bool aligning = AutoPick_AligningFrame();
    K230DropAlignment frame;
    bool measured = aligning && K230_GetDropAlignment(&frame) && HAL_GetTick() - frame.received_ms <= FRAME_FRESH_MS;
    bool drop_visible = dropping && K230_GetDropObservation(&drop);
    K230DropGuide guide;
    bool partial = dropping && !drop_visible && K230_GetDropGuide(&guide);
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
    } else if (measured) camera = frame.edge == 'B' ? "BOTTOM EDGE" : "FIND BOTTOM";
    else if (drop_visible) camera = "DROP FRAME";
    else if (partial && guide.image_edge) camera = "PARTIAL FRAME";
    else if (partial) camera = guide.clipped ? "FRAME CLIPPED" : "FRAME OCCLUDED";
    else if (dropping) camera = "WAIT FRAME";
#ifdef H7_FIFTH_PICK_DEBUG
    snprintf(screen->clock, sizeof(screen->clock), "STATION 5 TEST");
#else
    snprintf(screen->clock, sizeof(screen->clock), "PICK TEST  %lu MHz",
             (unsigned long)(SystemCoreClock / 1000000U));
#endif
    snprintf(screen->camera, sizeof(screen->camera), "K230  %s", camera);
    if (fresh && view == K230_PICK_PIXEL)
        snprintf(screen->offset, sizeof(screen->offset), "U %+d   V %+d px", (int)pixel.du, (int)pixel.dv);
    else if (measured)
        snprintf(screen->offset, sizeof(screen->offset), "%c X%u  %u%%", frame.edge,
                 (unsigned)frame.u, (unsigned)frame.visible_percent);
    else if (drop_visible)
        snprintf(screen->offset, sizeof(screen->offset), "DROP U %u V %u", (unsigned)drop.u, (unsigned)drop.v);
    else if (partial && guide.image_edge) {
        const char *edge = guide.image_edge == 'T' ? "TOP" : guide.image_edge == 'B' ? "BOTTOM" :
                           guide.image_edge == 'L' ? "LEFT" : "RIGHT";
        snprintf(screen->offset, sizeof(screen->offset), "MISSING %s", edge);
    } else if (partial) {
        const char *direction = guide.direction == 'R' ? "RIGHT" : guide.direction == 'L' ? "LEFT" :
                                guide.direction == 'F' ? "FORWARD" : "BACK";
        snprintf(screen->offset, sizeof(screen->offset), "%s %s  %u%%", guide.clipped ? "MOVE" : "TRY",
                 direction, (unsigned)guide.visible_percent);
    }
    else if (aligned && !dropping)
        snprintf(screen->offset, sizeof(screen->offset), "LAST U %+d  V %+d px", (int)pixel.du, (int)pixel.dv);
    else
        snprintf(screen->offset, sizeof(screen->offset), "U --   V -- px");
    if (AutoPick_Placing())
        snprintf(screen->centered, sizeof(screen->centered), "ARM  %s", AutoPick_Status());
    else if (aligning)
        snprintf(screen->centered, sizeof(screen->centered), "FRAME LOCK %u/%u", AutoPick_StableFrames(), FRAME_READY_FRAMES);
    else if (observing || aligned)
        snprintf(screen->centered, sizeof(screen->centered), "CENTER  %u/%u", AutoPick_StableFrames(), AUTO_PICK_READY_FRAMES);
    else
        snprintf(screen->centered, sizeof(screen->centered), "CENTER  --");
    screen->stage = StationRoute_Status();
}
