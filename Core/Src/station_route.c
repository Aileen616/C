#include "station_route.h"
#include "line_follow.h"
#include "tracking.h"
#include "motor.h"
#include "main.h"
#include "hmi.h"

typedef enum {
    IDLE, CALIBRATING, STRAIGHT, CURVE, APPROACH, SETTLING, AT_TARGET,
    WAIT_LINE, WAIT_IMU, ALIGN_LINE, HOLD_STILL, LINE_LOST, DRIVE_FAULT,
    RUN_LIMIT, STOP_KEY, CHECK_STOP, HEADING_ERROR
} RouteState;

typedef enum { MARKER_ARMED, ON_MARKER, BETWEEN_MARKERS } MarkerPhase;

enum {
    PERIOD_MS = 10, MAX_STEP_MS = 45, FRESH_LINE_MS = 45, LOST_LINE_MS = 55,
    GYRO_SAMPLES = 90, CROSS_FRAMES = 3, CROSS_ENTRY_MS = 160, SETTLE_MS = 160,
    GRAB_MS = 1000, PARK_TIMEOUT_MS = 3000,
    CLEAR_FRAMES = 4, FIRST_SEGMENT_MS = 12500, NEXT_SEGMENT_MS = 16000
};
/* 横线厚约 20 mm，目标站从初次检测前沿起慢走 6 mm，余量留给刹停。 */
static const float cross_advance_mm = 6.0f;
/* 相邻抓取点纵向约 470 mm。用有符号前进距离排除重复标记和漏站，横移不计入间距。 */
static const float min_station_spacing_mm = 235.0f, max_station_spacing_mm = 650.0f;
static struct {
    RouteState state;
    StationTarget target, usb_request;
    MarkerPhase marker;
    bool screen_controlled, grabbing;
    uint32_t tick_ms, segment_ms, last_line_ms, settle_ms, grab_ms, line_seq, gyro_seq;
    unsigned samples, wide_frames, bend_frames, stations_seen, clear_frames;
    float bias_sum, bias, line_offset, cross_start_mm, last_marker_mm, segment_travel_mm;
} route = { .target = STATION_FIFTH };

bool StationRoute_Active(void)
{
    return route.state >= CALIBRATING && route.state <= SETTLING;
}

unsigned StationRoute_StateId(void) { return (unsigned)route.state; }
unsigned StationRoute_StationsSeen(void) { return route.stations_seen; }
StationTarget StationRoute_Target(void) { return route.target; }
bool StationRoute_Grabbing(void) { return route.grabbing; }

const char *StationRoute_Status(void)
{
    static const char *const labels[] = {
        [IDLE]="READY", [CALIBRATING]="GYRO ZERO", [STRAIGHT]="STRAIGHT",
        [CURVE]="SIDE TRACK", [APPROACH]="CROSS", [SETTLING]="BRAKING",
        [WAIT_LINE]="WAIT LINE", [WAIT_IMU]="WAIT IMU",
        [ALIGN_LINE]="ALIGN LINE", [HOLD_STILL]="HOLD STILL", [LINE_LOST]="LINE LOST",
        [DRIVE_FAULT]="DRIVE FAULT", [RUN_LIMIT]="RUN LIMIT",
        [STOP_KEY]="STOP KEY", [CHECK_STOP]="CHECK STOP", [HEADING_ERROR]="HEADING ERR"
    };
    static const char *const grab_labels[] = {"", "GRAB 1", "GRAB 2", "GRAB 3", "GRAB 4", "GRAB 5"};
    if (route.grabbing) return grab_labels[route.stations_seen];
    if (route.state == AT_TARGET) {
        if (route.target == STATION_FIFTH) return "STOP 5";
        return route.target == STATION_THIRD ? "STOP 3" : "STOP 1";
    }
    if (route.target == STATION_THIRD && (route.state == STRAIGHT || route.state == CURVE) &&
        route.marker == ON_MARKER)
        return route.stations_seen == 1 ? "PASS 1" : "PASS 2";
    if (route.state == IDLE || route.state == WAIT_LINE || route.state == WAIT_IMU ||
        route.state == ALIGN_LINE) {
        TrackingDigitalSample sample;
        ImuGyroSample gyro;
        if (!Tracking_GetDigital(&sample) || HAL_GetTick() - sample.timestamp_ms >= FRESH_LINE_MS)
            return labels[WAIT_LINE];
        if (!Imu_GetGyro(&gyro)) return labels[WAIT_IMU];
        LineReading line = LineFollow_Decode(sample.black_mask);
        return (line.normal && line.offset >= -1.5f && line.offset <= 1.5f) ? labels[IDLE] : labels[ALIGN_LINE];
    }
    return labels[route.state];
}

static void finish(RouteState state)
{
    Motor_Stop();
    route.grabbing = false;
    route.state = state;
}

void StationRoute_Cancel(void)
{
    route.usb_request = 0;
    if (StationRoute_Active()) finish(STOP_KEY);
}

static bool read_sensors(uint32_t now, TrackingDigitalSample *line, ImuGyroSample *gyro)
{
    if (!Tracking_GetDigital(line) || now - line->timestamp_ms >= FRESH_LINE_MS) {
        finish(WAIT_LINE);
        return false;
    }
    if (!Imu_GetGyro(gyro)) {
        finish(WAIT_IMU);
        return false;
    }
    return true;
}

static bool centered(LineReading line)
{
    return line.normal && line.offset >= -1.5f && line.offset <= 1.5f;
}

void StationRoute_RequestUsbStart(StationTarget target)
{
    if (!StationRoute_Active() &&
        (target == STATION_FIRST || target == STATION_THIRD || target == STATION_FIFTH))
        route.usb_request = target;
}

static void start_run(StationTarget target, bool screen_controlled)
{
    if (StationRoute_Active() || Motor_IsActive()) return;
    uint32_t now = HAL_GetTick();
    TrackingDigitalSample line;
    ImuGyroSample gyro;
    if (!read_sensors(now, &line, &gyro)) return;
    if (!centered(LineFollow_Decode(line.black_mask))) {
        finish(ALIGN_LINE);
        return;
    }
    route.state = CALIBRATING;
    route.target = target;
    route.stations_seen = route.clear_frames = 0;
    route.marker = MARKER_ARMED;
    route.last_marker_mm = route.segment_travel_mm = 0;
    route.screen_controlled = screen_controlled;
    route.tick_ms = route.segment_ms = now;
    route.samples = route.wide_frames = route.bend_frames = 0;
    route.bias_sum = route.bias = route.line_offset = 0;
    route.line_seq = line.sequence;
    route.gyro_seq = gyro.sequence;
    LineFollow_Reset();
}

static void calibrate(uint32_t now, const ImuGyroSample *gyro, LineReading line)
{
    if (!centered(line)) {
        finish(ALIGN_LINE);
        return;
    }
    for (unsigned i = 0; i < 3; ++i) {
        if (gyro->dps[i] < -3.0f || gyro->dps[i] > 3.0f) {
            finish(HOLD_STILL);
            return;
        }
    }
    if (LineFollow_DistanceMm() > 1.0f || now - route.segment_ms > 2000U) {
        finish(HOLD_STILL);
        return;
    }
    if (gyro->sequence == route.gyro_seq) return;
    route.gyro_seq = gyro->sequence;
    route.bias_sum += gyro->dps[2];
    if (++route.samples == GYRO_SAMPLES) {
        route.bias = route.bias_sum / GYRO_SAMPLES;
        LineFollow_Reset();
        route.segment_ms = route.last_line_ms = now;
        route.line_offset = line.offset;
        route.state = STRAIGHT;
        if (!LineFollow_Drive(80, line.offset, true, PERIOD_MS)) finish(DRIVE_FAULT);
    }
}

static void start_next_segment(uint32_t now)
{
    route.marker = ON_MARKER;
    route.segment_ms = route.last_line_ms = now;
    route.segment_travel_mm = LineFollow_DistanceMm();
}

static void observe_marker(uint32_t now, float forward_mm)
{
    route.clear_frames = 0;
    if (route.marker == ON_MARKER) {
        route.last_line_ms = now;
        return;
    }
    if (route.marker != MARKER_ARMED) return;
    if (route.wide_frames == 0) route.cross_start_mm = forward_mm;
    if (++route.wide_frames < CROSS_FRAMES) return;
    route.wide_frames = 0;
    route.last_line_ms = now;
    route.last_marker_mm = route.cross_start_mm;
    ++route.stations_seen;
    if (route.target == STATION_FIFTH || route.stations_seen == (unsigned)route.target) {
        route.state = APPROACH;
        return;
    }
    /* 原三站试跑仍直接通过前两站。 */
    start_next_segment(now);
}

static void process_station_stop(uint32_t now, LineReading line)
{
    uint32_t braked_ms = now - route.settle_ms;
    if (braked_ms < SETTLE_MS) return;
    if (!line.cross || braked_ms >= PARK_TIMEOUT_MS) {
        finish(CHECK_STOP);
        return;
    }
    if (route.target != STATION_FIFTH) {
        finish(AT_TARGET);
        return;
    }
    /* 每轮至少静止 160 ms 才开始计时。停顿中仍读 IMU 和编码器，若轮子移动则重新计时。 */
    if (!LineFollow_WheelsStill(SETTLE_MS)) {
        route.grabbing = false;
        return;
    }
    if (!route.grabbing) {
        route.grabbing = true;
        route.grab_ms = now;
    }
    if (now - route.grab_ms < GRAB_MS) return;
    if (route.stations_seen == STATION_FIFTH) {
        finish(AT_TARGET);
        return;
    }
    route.grabbing = false;
    start_next_segment(now);
    route.state = CURVE;
    LineFollow_PrepareRestart();
    if (!LineFollow_Drive(42.0f, 0, false, PERIOD_MS)) finish(DRIVE_FAULT);
}

static void observe_line(LineReading line, uint32_t now)
{
    if (route.state == APPROACH) return;
    if (line.cross) {
        observe_marker(now, LineFollow_ForwardMm());
        return;
    }
    route.wide_frames = 0;
    if (!line.normal) {
        route.clear_frames = 0;
        route.bend_frames = 0;
        return;
    }
    route.last_line_ms = now;
    /* 连续恢复窄线且车头已驶出横线，才允许识别下一站。 */
    float since_marker = LineFollow_ForwardMm() - route.last_marker_mm;
    if (route.marker == ON_MARKER && ++route.clear_frames >= CLEAR_FRAMES && since_marker >= 40.0f)
        route.marker = BETWEEN_MARKERS;
    if (route.marker == BETWEEN_MARKERS && since_marker >= min_station_spacing_mm)
        route.marker = MARKER_ARMED;
    route.line_offset = line.offset;
    /* 不按起步里程硬切换：前置探头可能刚出发就已经接近左弯。 */
    if (route.state == STRAIGHT) {
        if (line.offset >= 1.0f || line.offset <= -1.0f) {
            if (++route.bend_frames >= 4) route.state = CURVE;
        } else {
            route.bend_frames = 0;
        }
    }
}

void StationRoute_Process(void)
{
    bool start = false, stop = false;
    HmiButton button;
    while ((button = Hmi_TakeButton()) != HMI_BUTTON_NONE) {
        start |= button == HMI_BUTTON_1;
        stop |= button == HMI_BUTTON_2;
    }
    StationTarget usb_target = route.usb_request;
    route.usb_request = 0;
    if (stop || (StationRoute_Active() && route.screen_controlled && !Hmi_IsOnline())) {
        StationRoute_Cancel();
        return;
    }
    if (usb_target) start_run(usb_target, false);
    else if (start && Hmi_IsOnline()) start_run(STATION_FIFTH, true);
    if (!StationRoute_Active()) return;
    uint32_t now = HAL_GetTick();
    uint32_t elapsed = now - route.tick_ms;
    if (elapsed < PERIOD_MS) return;
    route.tick_ms = now;
    TrackingDigitalSample sample;
    ImuGyroSample gyro;
    if (!read_sensors(now, &sample, &gyro)) return;
    LineReading line = LineFollow_Decode(sample.black_mask);
    if (elapsed > MAX_STEP_MS) {
        finish(DRIVE_FAULT);
        return;
    }
    LineFollow_Update(&gyro, route.bias, elapsed);
    if (route.state == CALIBRATING) {
        calibrate(now, &gyro, line);
        return;
    }
    float yaw = LineFollow_YawDeg();
    if (yaw < -12.0f || yaw > 12.0f) {
        finish(HEADING_ERROR);
        return;
    }
    if (route.state == SETTLING) {
        process_station_stop(now, line);
        return;
    }
    if (!Motor_IsActive()) {
        finish(DRIVE_FAULT);
        return;
    }
    bool first_segment = route.stations_seen == 0 ||
                         (route.state == APPROACH && route.target == STATION_FIRST);
    float since_marker = LineFollow_ForwardMm() - route.last_marker_mm;
    if (now - route.segment_ms >= (first_segment ? FIRST_SEGMENT_MS : NEXT_SEGMENT_MS) ||
        LineFollow_DistanceMm() - route.segment_travel_mm >= (first_segment ? 760.0f : 850.0f) ||
        (route.stations_seen == 0 && LineFollow_ForwardMm() > 550.0f) ||
        (!first_segment && since_marker > max_station_spacing_mm)) {
        finish(RUN_LIMIT);
        return;
    }
    if (route.marker == ON_MARKER && since_marker > 100.0f) {
        finish(CHECK_STOP);
        return;
    }
    if (sample.sequence != route.line_seq) {
        route.line_seq = sample.sequence;
        observe_line(line, now);
    }
    if (route.state == APPROACH) {
        if (!line.cross || LineFollow_ForwardMm() - route.cross_start_mm >= cross_advance_mm) {
            finish(SETTLING);
            route.settle_ms = now;
            return;
        }
    } else if (!route.wide_frames) {
        /* 中央和远端同时见黑时短暂慢行，等待单侧横线铺开；全白仍按原时限停车。 */
        unsigned timeout = line.cross_entry ? CROSS_ENTRY_MS : LOST_LINE_MS;
        if (now - route.last_line_ms >= timeout) {
            finish(LINE_LOST);
            return;
        }
    }
    bool slow = !line.normal || route.state == APPROACH;
    float speed = slow ? 42.0f : route.state == CURVE ? 70.0f : 80.0f;
    /* 宽线的重心不能用来横移；车头参考仍是起步航向。 */
    if (!LineFollow_Drive(speed, route.line_offset, !slow, elapsed))
        finish(DRIVE_FAULT);
}
