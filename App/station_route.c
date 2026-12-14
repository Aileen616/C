#include "station_route.h"
#include "line_follow.h"
#include "tracking.h"
#include "motor.h"
#include "main.h"
#include "hmi.h"
#include "auto_pick.h"
#include "arm_servo.h"
#include <math.h>
#include <stdio.h>

typedef enum {
    IDLE, CALIBRATING, STRAIGHT, CURVE, APPROACH, SETTLING, AT_TARGET,
    WAIT_LINE, WAIT_IMU, ALIGN_LINE, HOLD_STILL, LINE_LOST, DRIVE_FAULT,
    RUN_LIMIT, STOP_KEY, CHECK_STOP, HEADING_ERROR, RIGHT_PICK,
    SEEK_THREE, STATION_PICK, RETURN_TO_LINE, FIND_ROUTE, PICK_FAILED, CHECK_RETURN,
    SETTLE_THREE, PICK_GYRO_ZERO, PLACE_CROSS,
    REPEAT_RETURN = 28, REPEAT_READY, /* 27 是旧固件放框后停车的遥测编号。 */
    REPEAT_CHECK_START, ARM_HOME, HOME_TIMEOUT, OPEN_FIRST, WAIT_FIFTH_ARM, WAIT_PICK_POSE,
    FIFTH_TURN, FIFTH_PICK, TURN_TIMEOUT, BRAKE_CONFIRM, INIT_HOME1, INIT_GYRO, CENTER_RETURN_LINE,
    FIFTH_TURN_LEFT, PLACE_FRAME
} RouteState;

typedef enum { FROM_ORIGIN, FROM_GRIP_POSITION, FROM_REPEAT_POSITION, FROM_FIFTH_CROSS,
               FROM_TRIAL_CROSS } StartPosition;
#if !defined(H7_FIFTH_PICK_DEBUG)
#if defined(H7_PICK_REPEAT)
static const StartPosition first_start = FROM_REPEAT_POSITION;
#else
static const StartPosition first_start = FROM_ORIGIN;
#endif
#endif

typedef enum { MARKER_ARMED, ON_MARKER, BETWEEN_MARKERS } MarkerPhase;

/* 从第一站开始。抬升 A 由取块侧决定。动作时间只用于插值，不含到位等待。
 * 五次曲线峰值加速度正比于行程 / 时间²。按上一版各轴同阶段的峰值加速度
 * 和现有峰值速度上限离线取最短整帧时长，肩肘共用两轴所需的较长时间。 */
#define BLOCK_STOP(side, finish, b, c, a, lift, bin, back, home) \
    {side, finish, b, c, a, lift, bin, back, home, "BIN HOLD " #a}
static const PickStop pick_stops[STATION_FIFTH] = {
    /* 取块侧    放完回位        B   C  框上A   抬升  转框 转回  回位 (ms) */
    BLOCK_STOP(PICK_RIGHT, READY_AT_HOME2,   71, 29, 102, 1180, 560, 700, 1120),
    BLOCK_STOP(PICK_LEFT,  READY_AT_HOME1,   71, 29,  80, 1180, 580, 700, 1120),
    BLOCK_STOP(PICK_RIGHT, READY_AT_HOME2,   90, 51, 101, 1000, 580, 680,  940),
    BLOCK_STOP(PICK_LEFT,  READY_AT_HOME2,   90, 51,  82, 1000, 580, 580,  940),
    BLOCK_STOP(PICK_LEFT,  FINAL_DROP_HOME1, 90, 51,  82, 1000, 580, 680,  940)
};
#undef BLOCK_STOP

enum {
    PERIOD_MS = 10, MAX_STEP_MS = 45, FRESH_LINE_MS = 45, LOST_LINE_MS = 55,
    GYRO_SAMPLES = 90, CROSS_FRAMES = 3, CROSS_ENTRY_MS = 160, SETTLE_MS = 160,
    RIGHT_THREE_MASK = 0xE0U, LEFT_THREE_MASK = 0x07U, THREE_FRAMES = 3,
    PARK_TIMEOUT_MS = 3000, TURN_TIMEOUT_MS = 12000,
    CLEAR_FRAMES = 4, FIRST_SEGMENT_MS = 12500, NEXT_SEGMENT_MS = 16000
};
/* 横线厚约 20 mm，目标站从初次检测前沿起慢走 6 mm，余量留给刹停。 */
static const float cross_advance_mm = 6.0f;
/* 站距预测只负责限速；下面是首次带载复测的制动参数。 */
static const float station_pitch_mm = 470.0f, approach_margin_mm = 25.0f;
static const float brake_decel_mm_s2 = 450.0f, brake_delay_s = 0.050f, entry_mm_s = 42.0f;
/* 起点到第一条横线较短；确认首弯后用实测的剩余距离修正停车点预测。 */
static const float first_station_mm = 330.0f;
static const float first_bend_entry_mm = 110.0f, first_bend_outer_mm_s = 95.0f;
/* 只在首弯以后的最后约 85 mm 使用后续站的进站速度曲线。 */
static const float first_approach_mm = 85.0f;
/* 三次实车记录为 203~208 mm；制动余量由各站共用的 approach_margin_mm 提供。 */
static const float first_bend_to_station_mm = 205.0f;
static const float straight_base_mm_s = 210.0f;
static const float curve_base_mm_s = 155.0f;
/* 横移前后的纵向坐标均以本站刹稳位置为零。单位分别为 mm、mm/s。 */
static const float seek_forward_tolerance_mm = 1.0f;
static const float seek_forward_gain = 5.0f, seek_forward_limit_mm_s = 18.0f;
/* 斜移速度为单轴分量；找到窄线后独立限距并横移收中。 */
static const float return_fast_mm_s = 175.0f, return_near_mm_s = 55.0f;
static const float return_diagonal_scale = 5.0f, return_probe_limit_mm = 45.0f, return_center_limit_mm = 100.0f;
/* 相邻抓取点纵向约 470 mm。用有符号前进距离排除重复标记和漏站，横移不计入间距。 */
static const float min_station_spacing_mm = 235.0f, max_station_spacing_mm = 650.0f;
static struct {
    RouteState state;
    StationTarget target, usb_request;
    StartPosition start_position;
    MarkerPhase marker;
    bool screen_controlled, screen_prepared;
    uint32_t tick_ms, segment_ms, last_line_ms, settle_ms, home2_ms, line_seq, gyro_seq;
    unsigned samples, wide_frames, bend_frames, stations_seen, clear_frames;
    float bias_sum, bias, line_offset, cross_start_mm, last_marker_mm, segment_travel_mm;
    float first_bend_mm;
} route = { .target = STATION_FIFTH };

/* 最近一次停车的编码器记录。位置均用同一纵向里程坐标。 */
static struct {
    unsigned station;
    float entry_speed, edge_mm, brake_mm, rest_mm;
    bool braking, stopped;
    uint32_t report_ms;
} park;

/* 每站独立记录原点，横向正值始终表示车左。 */
static struct {
    const PickStop *stop;
    RoutePosition origin, delta;
    float start_distance, travel;
    uint32_t phase_ms;
    unsigned stable;
    float return_sign, return_start_mm, return_limit_mm;
    float last_line_left_mm, last_line_offset, search_sign;
    uint32_t last_seen_ms;
    const char *return_fault;
    uint32_t fault_elapsed_ms, fault_report_ms;
    uint8_t return_mask;
    bool recorded, braking, trimmed, correcting_forward;
} detour;

static bool off_route(void)
{
    return (route.state >= SEEK_THREE && route.state <= FIND_ROUTE) ||
           route.state == CENTER_RETURN_LINE || route.state == SETTLE_THREE || route.state == WAIT_PICK_POSE ||
           route.state == REPEAT_RETURN || route.state == REPEAT_CHECK_START;
}

bool StationRoute_Active(void)
{
    return (route.state >= CALIBRATING && route.state <= SETTLING) || route.state == BRAKE_CONFIRM ||
           route.state == PICK_GYRO_ZERO || route.state == ARM_HOME || route.state == WAIT_FIFTH_ARM ||
           route.state == INIT_HOME1 || route.state == INIT_GYRO ||
           route.state == FIFTH_TURN || route.state == FIFTH_PICK || route.state == FIFTH_TURN_LEFT ||
           route.state == PLACE_FRAME || off_route() || AutoPick_Active();
}

unsigned StationRoute_StateId(void)
{
    /* USB 试跑工具将 5 识别为正在刹停，两个停车确认阶段共用该编号。 */
    return route.state == BRAKE_CONFIRM ? SETTLING : (unsigned)route.state;
}
unsigned StationRoute_StationsSeen(void) { return route.stations_seen; }
StationTarget StationRoute_Target(void) { return route.target; }
bool StationRoute_Grabbing(void) { return AutoPick_Active(); }

const char *StationRoute_Status(void)
{
    if (route.state == RIGHT_PICK || route.state == STATION_PICK || route.state == FIFTH_PICK ||
        route.state == PLACE_FRAME || route.state == PICK_FAILED)
        return AutoPick_Status();
    if (route.state == CHECK_RETURN && detour.return_fault) return detour.return_fault;
    if (route.state == CENTER_RETURN_LINE) return "CENTER LINE";
    if (route.state == SEEK_THREE) return detour.stop->side == PICK_RIGHT ? "LEFT TO R3" : "RIGHT TO L3";
    if (route.state == SETTLE_THREE) return detour.stop->side == PICK_RIGHT ? "R3 BRAKE" : "L3 BRAKE";
    if (route.state == WAIT_PICK_POSE) return detour.stop->side == PICK_RIGHT ? "WAIT HOME1" : "WAIT HOME2";
    static const char *const labels[] = {
        [IDLE]="READY", [CALIBRATING]="GYRO ZERO", [PICK_GYRO_ZERO]="GYRO ZERO", [STRAIGHT]="STRAIGHT",
        [CURVE]="SIDE TRACK", [APPROACH]="CROSS", [SETTLING]="BRAKING",
        [WAIT_LINE]="WAIT LINE", [WAIT_IMU]="WAIT IMU",
        [ALIGN_LINE]="ALIGN LINE", [HOLD_STILL]="HOLD STILL", [LINE_LOST]="LINE LOST",
        [DRIVE_FAULT]="DRIVE FAULT", [RUN_LIMIT]="RUN LIMIT",
        [STOP_KEY]="STOP KEY", [CHECK_STOP]="CHECK STOP", [HEADING_ERROR]="HEADING ERR",
        [RETURN_TO_LINE]="DIAG TO LINE", [FIND_ROUTE]="EXIT CROSS",
        [CHECK_RETURN]="CHECK RETURN", [PLACE_CROSS]="PLACE ON CROSS", [WAIT_FIFTH_ARM]="WAIT HOME2",
        [FIFTH_TURN]="TURN RIGHT 90", [TURN_TIMEOUT]="TURN TIMEOUT", [BRAKE_CONFIRM]="CHECK CROSS",
        [REPEAT_RETURN]="RETURN START", [REPEAT_READY]="BACK AT START", [REPEAT_CHECK_START]="WAIT START MASK",
        [ARM_HOME]="ARM HOME", [HOME_TIMEOUT]="HOME TIMEOUT", [OPEN_FIRST]="OPEN FIRST",
        [INIT_HOME1]="INIT HOME1", [INIT_GYRO]="INIT GYRO", [FIFTH_TURN_LEFT]="TURN LEFT 90"
    };
    if (route.state == AT_TARGET)
        return route.target == STATION_SECOND ? "STOP 2" : "FRAME PLACED";
    if (route.target == STATION_SECOND && (route.state == STRAIGHT || route.state == CURVE) &&
        route.marker == ON_MARKER)
        return route.stations_seen == 0 ? "LEAVE START" : "PASS 1";
    if (route.state == IDLE || route.state == WAIT_LINE || route.state == WAIT_IMU ||
        route.state == ALIGN_LINE) {
        if (route.state == IDLE && !route.screen_prepared) return "INIT FIRST";
        TrackingDigitalSample sample;
        ImuGyroSample gyro;
#if defined(H7_PICK_REPEAT) || defined(H7_FIFTH_PICK_DEBUG)
        if (route.state == IDLE) return Imu_GetGyro(&gyro) ? "PICK TEST" : labels[WAIT_IMU];
#endif
        /* 原地抓取本身不需要黑线，陀螺仪掉线停车时优先显示真实原因。 */
        if (route.state == WAIT_IMU && !Imu_GetGyro(&gyro)) return labels[WAIT_IMU];
        if (!Tracking_GetDigital(&sample) || HAL_GetTick() - sample.timestamp_ms >= FRESH_LINE_MS)
            return labels[WAIT_LINE];
        if (!Imu_GetGyro(&gyro)) return labels[WAIT_IMU];
        LineReading line = LineFollow_Decode(sample.black_mask);
        if (!line.normal || line.offset < -1.5f || line.offset > 1.5f) return labels[ALIGN_LINE];
        return route.screen_prepared ? labels[IDLE] : "INIT FIRST";
    }
    return labels[route.state];
}

static void finish(RouteState state)
{
    bool placing_frame = route.state == PLACE_FRAME;
    if (route.start_position == FROM_FIFTH_CROSS && (route.state == FIFTH_TURN || route.state == WAIT_FIFTH_ARM))
        ArmServo_Hold();
    if (route.state == ARM_HOME || route.state == INIT_HOME1) ArmServo_Hold();
    AutoPick_Cancel();
    Motor_Stop();
    route.state = state;
    if (placing_frame) K230_ShowDropStatus(StationRoute_Status());
}

void StationRoute_Cancel(void)
{
    route.usb_request = 0;
    route.screen_prepared = false;
    if (StationRoute_Active()) finish(STOP_KEY);
}

static bool read_sensors(uint32_t now, bool need_line, TrackingDigitalSample *line, ImuGyroSample *gyro)
{
    /* 三灯确认后用视觉抓取；夹稳开始回线时立即恢复循迹采样。 */
    if (!need_line) {
        *line = (TrackingDigitalSample){0};
    } else if (!Tracking_GetDigital(line) || now - line->timestamp_ms >= FRESH_LINE_MS) {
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
        (target == STATION_FIRST || target == STATION_SECOND || target == STATION_FIFTH))
        route.usb_request = target;
}

static void begin_repeat(uint32_t now);
static void launch_route(uint32_t now, LineReading line);

static void initialize_screen_run(void)
{
    if (StationRoute_Active() || Motor_IsActive()) return;
    K230_SetPickMode(K230_PICK_OFF);
    route.screen_prepared = false;
    route.screen_controlled = true;
    route.tick_ms = route.segment_ms = HAL_GetTick();
    route.state = INIT_HOME1;
    if (!ArmServo_AtHome()) ArmServo_Home();
}

static void start_run(StationTarget target, bool screen_controlled, StartPosition position)
{
    if (StationRoute_Active() || Motor_IsActive()) return;
    if (screen_controlled && !route.screen_prepared) {
        route.state = IDLE;
        return;
    }
    uint32_t now = HAL_GetTick();
    TrackingDigitalSample line;
    ImuGyroSample gyro;
    bool trial = position == FROM_TRIAL_CROSS;
    bool on_cross = trial || position == FROM_FIFTH_CROSS;
    if (!read_sensors(now, position == FROM_ORIGIN || on_cross, &line, &gyro)) return;
    LineReading reading = LineFollow_Decode(line.black_mask);
    if ((on_cross && !reading.cross) || (trial && line.black_mask != 0xFFU)) {
        finish(PLACE_CROSS);
        return;
    }
    if (position == FROM_ORIGIN && !centered(reading)) {
        finish(ALIGN_LINE);
        return;
    }
    if (!trial) {
        uint8_t angles[ARM_AXIS_COUNT];
        ArmServo_GetTarget(angles);
        if (angles[ARM_GRIPPER] != 0) { finish(OPEN_FIRST); return; }
    }
    if (screen_controlled && (fabsf(gyro.dps[0]) > 3 || fabsf(gyro.dps[1]) > 3 || fabsf(gyro.dps[2]) > 3)) {
        finish(HOLD_STILL);
        return;
    }
    bool resume = !screen_controlled && position == FROM_REPEAT_POSITION && route.state == REPEAT_READY;
    K230_SetPickMode(K230_PICK_OFF);
    route.screen_prepared = false;
    route.start_position = position;
    route.screen_controlled = screen_controlled;
    route.tick_ms = route.segment_ms = now;
    route.state = position == FROM_FIFTH_CROSS ? PICK_GYRO_ZERO : ARM_HOME;
    if (trial) route.state = CALIBRATING;
    Motor_Stop();
    if (!screen_controlled && route.state == ARM_HOME && !ArmServo_AtHome()) ArmServo_Home();
    if (resume) return; /* 后续测试保留第一次按键的原点和航向。 */
    detour.recorded = false;
    route.target = target;
    route.stations_seen = route.clear_frames = 0;
    route.marker = trial ? ON_MARKER : MARKER_ARMED;
    route.last_marker_mm = route.segment_travel_mm = 0;
    route.first_bend_mm = 0;
    route.samples = route.wide_frames = route.bend_frames = 0;
    park.braking = park.stopped = false;
    route.bias_sum = route.line_offset = 0;
    if (!screen_controlled) route.bias = 0;
    route.line_seq = line.sequence;
    route.gyro_seq = gyro.sequence;
    LineFollow_Reset();
    if (screen_controlled) launch_route(now, reading);
}

/* 整段循迹和停车点单测共用同一个离线起点与三灯搜索过程。 */
static void begin_station_detour(uint32_t now)
{
    /* 只有第一站原位重试沿用旧原点；后续各站都记录各自的停车坐标。 */
    if (route.stations_seen != 1 || route.start_position != FROM_REPEAT_POSITION || !detour.recorded)
        detour.origin = LineFollow_Position();
    detour.return_fault = NULL;
    detour.stop = &pick_stops[route.stations_seen - 1];
    detour.delta = (RoutePosition){0};
    detour.start_distance = LineFollow_PlanarMm();
    detour.travel = 0;
    detour.stable = 0;
    detour.braking = detour.trimmed = detour.correcting_forward = false;
    detour.recorded = true;
    detour.phase_ms = now;
    route.state = SEEK_THREE;
    LineFollow_PrepareRestart();
}

static void begin_repeat(uint32_t now)
{
    route.stations_seen = 1;
    begin_station_detour(now);
    route.state = REPEAT_CHECK_START;
}

static void check_repeat_start(uint32_t now)
{
    /* 在停车点等到有效循迹帧，再沿车身左侧搜索右三灯。 */
    TrackingDigitalSample sample;
    if (!Tracking_GetDigital(&sample) || now - sample.timestamp_ms >= FRESH_LINE_MS) {
        /* 八路模块上电有 20 秒预热，未收到第一帧不能当作已离开横线。 */
        if (now - detour.phase_ms > 23000U) finish(WAIT_LINE);
        return;
    }
    detour.phase_ms = now;
    /* 等待首帧期间积累的是静止时间，起步后才开始计算堵转时间。 */
    detour.braking = true;
    route.state = SEEK_THREE;
}

static void start_fifth_pick(void)
{
    route.state = FIFTH_PICK;
    AutoPick_Start(pick_stops[STATION_FIFTH - 1], K230_PICK_FIFTH);
}

static bool next_marker_is_stop(void)
{
    return route.target != STATION_SECOND || route.stations_seen + 1U == STATION_SECOND;
}

static float approach_cap(float remaining_mm, float arrival_mm_s)
{
    return sqrtf(arrival_mm_s * arrival_mm_s + 2.0f * brake_decel_mm_s2 * fmaxf(0, remaining_mm));
}

static float station_speed_limit(float since_marker, float speed)
{
    if (!next_marker_is_stop()) return INFINITY;
    float projected_mm = since_marker + approach_margin_mm + speed * brake_delay_s;
    if (route.start_position != FROM_ORIGIN || route.stations_seen != 0)
        return approach_cap(station_pitch_mm - projected_mm, entry_mm_s);

    float stop_mm = fmaxf(first_station_mm, route.first_bend_mm + first_bend_to_station_mm);
    if (route.state == CURVE && stop_mm - since_marker <= first_approach_mm)
        return approach_cap(stop_mm - projected_mm, entry_mm_s);

    /* 起点直线和首弯沿用 v2.3 的三项限速及原来的保守停车距离。 */
    float centered = fmaxf(0, 1.0f - fabsf(route.line_offset) / 1.5f);
    float center_speed = route.state == CURVE ? 220.0f : 190.0f;
    float bend_speed = first_bend_outer_mm_s + centered * (center_speed - first_bend_outer_mm_s);
    float bend_cap = approach_cap(first_bend_entry_mm - projected_mm, bend_speed);
    float early_cap = approach_cap(first_station_mm - projected_mm, 82.0f);
    float old_stop_mm = fmaxf(first_station_mm, route.first_bend_mm + 190.0f);
    return fminf(bend_cap, fminf(early_cap, approach_cap(old_stop_mm - projected_mm, entry_mm_s)));
}

static void launch_route(uint32_t now, LineReading line)
{
    if (route.start_position == FROM_REPEAT_POSITION) {
        begin_repeat(now);
    } else if (route.start_position == FROM_FIFTH_CROSS) {
        route.stations_seen = STATION_FIFTH;
        route.settle_ms = now;
        route.state = SETTLING;
    } else if (route.start_position == FROM_GRIP_POSITION) {
        route.state = RIGHT_PICK;
        AutoPick_Start(pick_stops[STATION_FIRST - 1], K230_PICK_STANDARD);
    } else {
        bool trial = route.start_position == FROM_TRIAL_CROSS;
        route.segment_ms = route.last_line_ms = now;
        route.line_offset = line.offset;
        route.state = STRAIGHT;
        if (!LineFollow_DriveLimited(trial ? entry_mm_s : straight_base_mm_s, line.offset,
                                     !trial, PERIOD_MS, station_speed_limit(0, 0))) finish(DRIVE_FAULT);
    }
}

static void calibrate(uint32_t now, const ImuGyroSample *gyro, LineReading line)
{
    bool preparing = route.state == INIT_GYRO;
    bool trial = route.start_position == FROM_TRIAL_CROSS;
    if (!preparing && (trial || route.start_position == FROM_FIFTH_CROSS) && !line.cross) {
        finish(PLACE_CROSS);
        return;
    }
    if (route.state == CALIBRATING && !trial && !centered(line)) {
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
        if (preparing) {
            route.screen_prepared = ArmServo_AtHome();
            route.state = IDLE;
        } else launch_route(now, line);
    }
}

static void start_next_segment(uint32_t now)
{
    route.marker = ON_MARKER;
    route.segment_ms = route.last_line_ms = now;
    route.segment_travel_mm = LineFollow_DistanceMm();
}

static bool time_to_brake(float forward_mm, float speed)
{
    float stopping_mm = speed * brake_delay_s + speed * speed / (2.0f * brake_decel_mm_s2);
    return forward_mm - route.cross_start_mm + stopping_mm >= cross_advance_mm;
}

static void brake_at_marker(uint32_t now, RouteState next)
{
    Motor_Stop();
    park.brake_mm = LineFollow_ForwardMm();
    park.braking = true;
    park.stopped = false;
    route.settle_ms = now;
    route.state = next;
}

static void count_marker(uint32_t now)
{
    route.wide_frames = 0;
    route.last_line_ms = now;
    route.last_marker_mm = route.cross_start_mm;
    ++route.stations_seen;
}

static void observe_marker(uint32_t now, float forward_mm)
{
    route.clear_frames = 0;
    if (route.marker == ON_MARKER) {
        route.last_line_ms = now;
        return;
    }
    if (route.marker != MARKER_ARMED) return;
    bool stop = next_marker_is_stop();
    float speed = fmaxf(0, LineFollow_ForwardSpeedMmS());
    if (route.wide_frames == 0) {
        route.cross_start_mm = forward_mm;
        if (stop) {
            park.station = route.stations_seen + 1U;
            park.edge_mm = forward_mm;
            park.entry_speed = speed;
            park.braking = park.stopped = false;
        }
    }
    if (++route.wide_frames < CROSS_FRAMES) {
        if (stop && time_to_brake(forward_mm, speed)) brake_at_marker(now, BRAKE_CONFIRM);
        return;
    }
    count_marker(now);
    if (stop) {
        route.state = APPROACH;
        return;
    }
    /* 底盘试跑直接通过第一条新横线。 */
    start_next_segment(now);
}

static void process_station_stop(uint32_t now, LineReading line, bool fresh)
{
    uint32_t braked_ms = now - route.settle_ms;
    bool still = braked_ms >= SETTLE_MS && LineFollow_WheelsStill(SETTLE_MS);
    if (still && park.braking && !park.stopped) {
        park.rest_mm = LineFollow_ForwardMm();
        park.stopped = true;
    }
    if (braked_ms >= PARK_TIMEOUT_MS) {
        finish(CHECK_STOP);
        return;
    }
    if (route.state == BRAKE_CONFIRM) {
        if (fresh) route.wide_frames = line.cross ? route.wide_frames + 1U : 0;
        if (route.wide_frames >= CROSS_FRAMES) {
            count_marker(now);
            route.state = SETTLING;
        }
        return;
    }
    if (!still || !line.cross) route.wide_frames = 0;
    else if (fresh) ++route.wide_frames;
    if (route.wide_frames < CROSS_FRAMES) return;
    if (route.target == STATION_SECOND) {
        finish(AT_TARGET);
    } else if (route.stations_seen >= STATION_FIRST && route.stations_seen < STATION_FIFTH) {
        begin_station_detour(now);
    } else if (route.stations_seen == STATION_FIFTH) {
        detour.recorded = false;
        if (route.start_position == FROM_FIFTH_CROSS) {
            route.home2_ms = now;
            if (!ArmServo_AtPose(ARM_HOME2_BASE, ARM_HOME_SHOULDER, ARM_HOME_ELBOW, ARM_HOME_GRIP))
                ArmServo_Home2();
        }
        LineFollow_BeginRelativeTurn(-90.0f);
        route.segment_ms = route.settle_ms = now;
        route.state = FIFTH_TURN;
    } else {
        finish(CHECK_STOP);
    }
}

/* 遥测 H7P1 使用毫米，依次为偏离停车点的前向、左向位移以及累计平移行程。 */
int StationRoute_FormatPickTravel(char *out, unsigned size)
{
    /* 终点改用 H7D1，避免第四站的旧偏移占用同一遥测缓冲区。 */
    if (route.state == PLACE_FRAME) return 0;
    uint32_t now = HAL_GetTick();
    if (route.state == CHECK_RETURN && detour.return_fault && now - detour.fault_report_ms >= 200U) {
        detour.fault_report_ms = now;
        return snprintf(out, size, "H7E1,%lu,%s,%02X,%lu,%ld,%ld\n", (unsigned long)now,
                        detour.return_fault, (unsigned)detour.return_mask, (unsigned long)detour.fault_elapsed_ms,
                        (long)lroundf(LineFollow_PlanarMm() - detour.return_start_mm),
                        (long)lroundf(detour.return_limit_mm));
    }
    if (park.stopped && now - park.report_ms >= 200U) {
        park.report_ms = now;
        return snprintf(out, size, "H7B1,%lu,%u,%ld,%ld,%ld,%ld\n", (unsigned long)now, park.station,
                        (long)lroundf(park.entry_speed), (long)lroundf(park.edge_mm),
                        (long)lroundf(park.brake_mm), (long)lroundf(park.rest_mm));
    }
    if (!detour.recorded) return 0;
    return snprintf(out, size, "H7P1,%lu,%u,%ld,%ld,%ld\n", (unsigned long)HAL_GetTick(),
                    StationRoute_StateId(), (long)lroundf(detour.delta.forward),
                    (long)lroundf(detour.delta.left), (long)lroundf(detour.travel));
}

static void detour_drive(float forward, float left, uint32_t elapsed)
{
    if (detour.braking) LineFollow_PrepareRestart();
    detour.braking = false;
    bool seeking = route.state == SEEK_THREE || route.state == SETTLE_THREE;
    bool ok = seeking ? LineFollow_DriveMap(forward, left, elapsed)
                      : LineFollow_DriveRecovery(forward, left, elapsed);
    if (!ok) finish(DRIVE_FAULT);
}

static void detour_brake(void)
{
    if (!detour.braking) Motor_Stop();
    detour.braking = true;
}

static void seek_three(uint32_t now, uint8_t black_mask, bool fresh, uint32_t elapsed)
{
    if (detour.travel > 480.0f || now - detour.phase_ms > 20000U) {
        finish(RUN_LIMIT);
        return;
    }
    /* 左右两站使用同一套边缘捕获和过冲回找逻辑。 */
    float offset = detour.delta.forward;
    float correction = -copysignf(fminf(fabsf(offset)*seek_forward_gain,
                                        seek_forward_limit_mm_s), offset);
    if (route.state == SEEK_THREE) {
        const uint8_t mask = detour.stop->side == PICK_RIGHT ? RIGHT_THREE_MASK : LEFT_THREE_MASK;
        const float seek_sign = detour.stop->side == PICK_RIGHT ? 1.0f : -1.0f;
        if (black_mask == mask) {
            detour.trimmed = true;
            detour_brake();
            if (fresh && detour.stable < THREE_FRAMES) ++detour.stable;
            if (detour.stable >= THREE_FRAMES && LineFollow_WheelsStill(SETTLE_MS))
                route.state = SETTLE_THREE;
        } else {
            detour.stable = 0;
            /* 从宽横线向目标端退出。只对包含目标三灯的宽图案加速。 */
            unsigned lights = LineFollow_Decode(black_mask).count;
            bool target_end = (black_mask & mask) == mask;
            bool past = (black_mask & ~mask) == 0;
            if ((target_end && lights == 4) || (black_mask && past)) detour.trimmed = true;
            float left = 57.0f;
            if (detour.trimmed) left = past ? -33.0f : 42.0f;
            else if (target_end && lights >= 6) left = 90.0f;
            else if (target_end && lights == 5) left = 69.0f;
            detour_drive(correction, seek_sign * left, elapsed);
        }
        return;
    }

    /* 先消除前漂，四轮停稳后再用独立的循迹帧复核最终停位。 */
    if (detour.correcting_forward && fabsf(offset) > seek_forward_tolerance_mm) {
        detour_drive(copysignf(fmaxf(16.0f, fabsf(correction)), correction), 0, elapsed);
        return;
    }
    detour_brake();
    detour.correcting_forward = false;
    if (!LineFollow_WheelsStill(SETTLE_MS)) return;
    if (fabsf(offset) > seek_forward_tolerance_mm) {
        detour.correcting_forward = true;
        return;
    }
    if (!fresh) return;
    if (black_mask == (detour.stop->side == PICK_RIGHT ? RIGHT_THREE_MASK : LEFT_THREE_MASK))
        route.state = WAIT_PICK_POSE;
    else {
        detour.stable = 0;
        route.state = SEEK_THREE;
    }
}

static void drive_return(float forward_error, float left_error, uint32_t elapsed)
{
    /* 保留到目标的方向比例，沿起步坐标系返回；两轴都到位后仍可由 IMU 原地回正。 */
    float distance = hypotf(forward_error, left_error);
    float scale = (fabsf(forward_error) <= 3 && fabsf(left_error) <= 3) ? 0 :
                  fminf(58.0f, fmaxf(22.0f, 3.0f * distance)) / distance;
    detour_drive(forward_error * scale, left_error * scale, elapsed);
}

static void resume_route(uint32_t now, LineReading line)
{
    route.wide_frames = route.clear_frames = route.bend_frames = 0;
    route.line_offset = line.normal ? line.offset : 0;
    start_next_segment(now); /* 本站已计数，驶离该横线后才允许计下一站。 */
    /* 抓取时的前后微调也算站距；已在横线前方捕获窄线即可解除本站锁定。 */
    if (LineFollow_ForwardMm() - route.last_marker_mm >= 40.0f) route.marker = BETWEEN_MARKERS;
    route.state = CURVE;
    LineFollow_PrepareRestart();
    if (!LineFollow_Drive(42.0f, route.line_offset, line.normal, PERIOD_MS)) finish(DRIVE_FAULT);
}

static void begin_return_to_line(uint32_t now)
{
    float left = detour.delta.left;
    detour.return_sign = detour.stop->side == PICK_RIGHT ? -1.0f : 1.0f;
    /* 若视觉对准已把车移到了主线另一侧，按实际横向位置回找。 */
    if (detour.return_sign * left > 12.0f) detour.return_sign = -detour.return_sign;
    detour.return_start_mm = LineFollow_PlanarMm();
    float lateral_budget = fminf(400.0f, fabsf(left) + 50.0f);
    detour.return_limit_mm = return_diagonal_scale * hypotf(lateral_budget, lateral_budget);
    detour.phase_ms = now;
    detour.braking = true;
    detour.stable = 0;
    detour.return_fault = NULL;
    detour.search_sign = 0;
    route.state = RETURN_TO_LINE;
}

static void return_fault(const char *reason, uint32_t now)
{
    detour.return_fault = reason;
    detour.fault_elapsed_ms = now - detour.phase_ms;
    finish(CHECK_RETURN);
}

static void center_return_line(uint32_t now, LineReading line, bool fresh, uint32_t elapsed)
{
    if (now - detour.phase_ms >= 1600U) { return_fault("CENTER TIME", now); return; }
    if (LineFollow_PlanarMm() - detour.return_start_mm >= detour.return_limit_mm) {
        return_fault("CENTER DIST", now);
        return;
    }
    if (line.normal) {
        if (fresh) {
            detour.last_line_left_mm = detour.delta.left;
            detour.last_line_offset = line.offset;
            detour.last_seen_ms = now;
            detour.search_sign = 0;
        }
        if (fabsf(line.offset) <= 1.0f) {
            if (fresh) ++detour.stable;
            if (detour.stable >= 2) resume_route(now, line);
            else if (!LineFollow_CenterOnLine(0, elapsed)) finish(DRIVE_FAULT);
            return;
        }
        detour.stable = 0;
        /* 边灯见线后只沿横向追线，不再向前斜推。 */
        float side = copysignf(45.0f + 35.0f * fabsf(line.offset), line.offset);
        if (!LineFollow_CenterOnLine(side, elapsed)) finish(DRIVE_FAULT);
        return;
    }
    detour.stable = 0;
    float back = detour.last_line_left_mm - detour.delta.left;
    float toward = detour.last_line_offset < 0 ? -1.0f : 1.0f;
    if (!detour.search_sign) {
        if (fabsf(detour.last_line_offset) > 1 && now - detour.last_seen_ms <= 180U &&
            -back * toward >= 0 && -back * toward < 16.0f) {
            if (!LineFollow_CenterOnLine(toward * 95.0f, elapsed)) finish(DRIVE_FAULT);
            return;
        }
        detour.search_sign = fabsf(back) > 0.35f ? copysignf(1.0f, back) : toward;
    }
    if (-back * detour.search_sign > 24.0f) { return_fault("CENTER LOST", now); return; }
    if (!LineFollow_CenterOnLine(detour.search_sign * return_near_mm_s, elapsed)) finish(DRIVE_FAULT);
}

static void return_to_route(uint32_t now, LineReading line, bool fresh, uint32_t elapsed)
{
    bool probe = route.state == FIND_ROUTE;
    float ahead = LineFollow_ForwardMm() - route.last_marker_mm;
    /* 离开停车横线后先处理有效窄线，让收中使用自己的行程和计时。 */
    if (route.state != CENTER_RETURN_LINE && fresh && line.normal && (ahead >= 18.0f || probe)) {
        if (detour.braking) LineFollow_PrepareRestart();
        detour.braking = false;
        route.state = CENTER_RETURN_LINE;
        detour.phase_ms = now;
        detour.return_start_mm = LineFollow_PlanarMm();
        detour.return_limit_mm = return_center_limit_mm;
        detour.stable = 0;
    }
    if (route.state == CENTER_RETURN_LINE) {
        center_return_line(now, line, fresh, elapsed);
        return;
    }
    if (now - detour.phase_ms >= 5000U) { return_fault(probe ? "PROBE TIME" : "DIAG TIME", now); return; }
    if (LineFollow_PlanarMm() - detour.return_start_mm >= detour.return_limit_mm) {
        return_fault(probe ? "PROBE DIST" : "DIAG DIST", now);
        return;
    }
    if (probe) {
        detour_drive(return_near_mm_s, 0, elapsed);
        return;
    }
    float room = station_pitch_mm - approach_margin_mm - return_probe_limit_mm - ahead;
    if (room <= 1.0f) { return_fault("DIAG FORWARD", now); return; }
    if (fabsf(detour.delta.left) <= 8.0f && line.cross) {
        detour_brake();
        if (fresh && detour.stable < CROSS_FRAMES) ++detour.stable;
        if (detour.stable >= CROSS_FRAMES && LineFollow_WheelsStill(40U)) {
            route.state = FIND_ROUTE;
            detour.return_start_mm = LineFollow_PlanarMm();
            detour.return_limit_mm = return_probe_limit_mm;
            detour.phase_ms = now;
            detour.stable = 0;
        }
        return;
    }
    detour.stable = 0;
    if (detour.braking) LineFollow_PrepareRestart();
    detour.braking = false;
    float speed = fminf(return_fast_mm_s, approach_cap(room - 8.0f, 22.0f));
    if (!LineFollow_DiagonalToLine(detour.return_sign * speed, elapsed)) finish(DRIVE_FAULT);
}

static void process_detour(uint32_t now, uint8_t black_mask, bool fresh, uint32_t elapsed)
{
    detour.return_mask = black_mask;
    RoutePosition pos = LineFollow_Position();
    detour.delta.forward = pos.forward - detour.origin.forward;
    detour.delta.left = pos.left - detour.origin.left;
    detour.travel = LineFollow_PlanarMm() - detour.start_distance;
    if (route.state == REPEAT_CHECK_START) {
        check_repeat_start(now);
    } else if (route.state == REPEAT_RETURN) {
        if (now - detour.phase_ms > 16000U) { finish(CHECK_RETURN); return; }
        if (fabsf(detour.delta.forward) <= 3 && fabsf(detour.delta.left) <= 3 &&
            fabsf(LineFollow_YawDeg()) <= 1.0f) {
            detour_brake();
            if (LineFollow_WheelsStill(SETTLE_MS))
                finish(route.stations_seen == 1 ? REPEAT_READY : PICK_FAILED);
        } else {
            drive_return(-detour.delta.forward, -detour.delta.left, elapsed);
        }
    } else if (route.state == SEEK_THREE || route.state == SETTLE_THREE) {
        AutoPick_PrepareVision(K230_PICK_STANDARD);
        seek_three(now, black_mask, fresh, elapsed);
    } else if (route.state == WAIT_PICK_POSE) {
        AutoPick_PrepareVision(K230_PICK_STANDARD);
        if (!AutoPick_Placing()) {
            route.state = STATION_PICK;
            AutoPick_Start(*detour.stop, K230_PICK_STANDARD);
        }
    } else if (route.state == STATION_PICK) {
        AutoPick_Process(elapsed);
        if (AutoPick_Placing()) {
            begin_return_to_line(now);
        } else if (!AutoPick_Active()) {
            if (route.start_position == FROM_REPEAT_POSITION && AutoPick_CanReturn()) {
                detour.phase_ms = now;
                detour.braking = true;
                route.state = REPEAT_RETURN;
            } else finish(PICK_FAILED);
        }
    } else {
        return_to_route(now, LineFollow_Decode(black_mask), fresh, elapsed);
    }
}

static void observe_line(LineReading line, uint32_t now)
{
    if (route.state == APPROACH) return;
    if (line.cross) {
        route.line_offset = 0;
        observe_marker(now, LineFollow_ForwardMm());
        return;
    }
    route.wide_frames = 0;
    if (!line.normal) {
        if (line.count) route.line_offset = 0; /* 宽线或多组黑点不能提供可靠的回找方向。 */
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
            if (++route.bend_frames >= 4) {
                route.state = CURVE;
                if (route.start_position == FROM_ORIGIN && route.stations_seen == 0 &&
                    since_marker >= 120.0f && since_marker <= 205.0f)
                    route.first_bend_mm = since_marker;
            }
        } else {
            route.bend_frames = 0;
        }
    }
}

static void turn_at_fifth(uint32_t now, uint32_t elapsed, float yaw_rate)
{
    bool left = route.state == FIFTH_TURN_LEFT;
    if (!left) AutoPick_PrepareVision(K230_PICK_FIFTH);
    /* 沿转向取正，使左右转共用越界和停稳判据。 */
    float error = LineFollow_HeadingErrorDeg() * (left ? -1.0f : 1.0f);
    if (route.state == WAIT_FIFTH_ARM && fabsf(error) > LINE_FOLLOW_TURN_TOLERANCE_DEG) {
        if (fabsf(error) > 12.0f) { finish(HEADING_ERROR); return; }
        route.segment_ms = now;
        route.state = FIFTH_TURN;
    }
    if (route.state != WAIT_FIFTH_ARM && now - route.segment_ms >= TURN_TIMEOUT_MS) { finish(TURN_TIMEOUT); return; }
    if (error > 102.0f || error < -12.0f) { finish(HEADING_ERROR); return; }
    if (fabsf(error) > LINE_FOLLOW_TURN_TOLERANCE_DEG) {
        route.settle_ms = now;
        if (!Motor_IsActive()) LineFollow_PrepareRestart();
        if (!LineFollow_TurnInPlace(elapsed)) finish(DRIVE_FAULT);
        return;
    }
    if (Motor_IsActive()) {
        Motor_Stop();
        route.settle_ms = now;
    }
    if (fabsf(yaw_rate) > 3.0f) route.settle_ms = now;
    if (now - route.settle_ms < SETTLE_MS || !LineFollow_WheelsStill(SETTLE_MS)) return;
    if (left) {
        route.state = FIFTH_PICK;
        return;
    }
    if (AutoPick_Placing()) {
        route.state = WAIT_FIFTH_ARM;
        return;
    }
    if (!ArmServo_AtPose(ARM_HOME2_BASE, ARM_HOME_SHOULDER, ARM_HOME_ELBOW, ARM_HOME_GRIP)) {
        if (route.start_position == FROM_FIFTH_CROSS) {
            if (now - route.home2_ms >= 24000U) finish(HOME_TIMEOUT);
            else route.state = WAIT_FIFTH_ARM;
            return;
        }
        finish(CHECK_STOP);
        return;
    }
    start_fifth_pick();
}

void StationRoute_Process(void)
{
    bool start = false, stop = false, init = false;
    HmiButton button;
    while ((button = Hmi_TakeButton()) != HMI_BUTTON_NONE) {
        start |= button == HMI_BUTTON_1;
        stop |= button == HMI_BUTTON_2;
        init |= button == HMI_BUTTON_3;
    }
    StationTarget usb_target = route.usb_request;
    route.usb_request = 0;
    if (route.screen_prepared && (!ArmServo_AtHome() || Motor_IsActive() || !Hmi_IsOnline()))
        route.screen_prepared = false;
    if (stop || (StationRoute_Active() && route.screen_controlled && !Hmi_IsOnline())) {
        StationRoute_Cancel();
        return;
    }
    if (init && Hmi_IsOnline()) initialize_screen_run();
    else if (usb_target == STATION_SECOND) start_run(STATION_SECOND, false, FROM_TRIAL_CROSS);
#ifdef H7_FIFTH_PICK_DEBUG
    else if (usb_target == STATION_FIRST || (start && Hmi_IsOnline()))
        start_run(STATION_FIFTH, usb_target != STATION_FIRST, FROM_FIFTH_CROSS);
#else
    else if (usb_target == STATION_FIFTH) start_run(STATION_FIFTH, false, FROM_ORIGIN);
    else if (usb_target == STATION_FIRST || (start && Hmi_IsOnline()))
        start_run(first_start == FROM_ORIGIN ? STATION_FIFTH : STATION_FIRST,
                  usb_target != STATION_FIRST, first_start);
#endif
    if (!StationRoute_Active() && route.state != REPEAT_READY) return;
    uint32_t now = HAL_GetTick();
    uint32_t elapsed = now - route.tick_ms;
    if (elapsed < PERIOD_MS) return;
    route.tick_ms = now;
    if (route.state == INIT_HOME1) {
        if (ArmServo_AtHome()) {
            LineFollow_Reset();
            route.bias = route.bias_sum = 0;
            route.samples = 0;
            route.segment_ms = now;
            route.state = INIT_GYRO;
        } else if (now - route.segment_ms >= 24000U) finish(HOME_TIMEOUT);
        return;
    }
    TrackingDigitalSample sample;
    ImuGyroSample gyro;
    bool need_line = route.state != INIT_GYRO && route.state != WAIT_PICK_POSE && route.state != STATION_PICK &&
                     route.state != RIGHT_PICK && route.state != WAIT_FIFTH_ARM &&
                     route.state != FIFTH_TURN && route.state != FIFTH_PICK && route.state != FIFTH_TURN_LEFT &&
                     route.state != PLACE_FRAME &&
                     route.state != REPEAT_RETURN && route.state != REPEAT_READY && route.state != REPEAT_CHECK_START &&
                     !((route.state == PICK_GYRO_ZERO || route.state == ARM_HOME) && (route.start_position == FROM_GRIP_POSITION ||
                                                        route.start_position == FROM_REPEAT_POSITION));
    if (!read_sensors(now, need_line, &sample, &gyro)) return;
    LineReading line = LineFollow_Decode(sample.black_mask);
    if (elapsed > MAX_STEP_MS) {
        finish(DRIVE_FAULT);
        return;
    }
    LineFollow_Update(&gyro, &route.bias, elapsed);
    if (route.state == ARM_HOME) {
        bool ready = ArmServo_AtHome();
        if (!ready) {
            if (now - route.segment_ms >= 24000U) finish(HOME_TIMEOUT);
            return;
        }
        if (route.start_position == FROM_REPEAT_POSITION && detour.recorded) begin_repeat(now);
        else {
            /* 机械臂停稳后才采集 IMU 零偏，回位耗时不计入标定超时。 */
            LineFollow_Reset();
            route.segment_ms = now;
            route.state = route.start_position == FROM_ORIGIN ? CALIBRATING : PICK_GYRO_ZERO;
        }
        return;
    }
    if (route.state == REPEAT_READY) return; /* 等下一次开始时继续积分，保留第一次的参考系。 */
    if (route.state == CALIBRATING || route.state == PICK_GYRO_ZERO || route.state == INIT_GYRO) {
        calibrate(now, &gyro, line);
        return;
    }
    bool turning = route.state == FIFTH_TURN || route.state == WAIT_FIFTH_ARM || route.state == FIFTH_TURN_LEFT;
    float yaw = LineFollow_HeadingErrorDeg();
    if (!turning && fabsf(yaw) > 12.0f) {
        finish(HEADING_ERROR);
        return;
    }
    if (route.state == PLACE_FRAME) {
        AutoPick_Process(elapsed);
        if (AutoPick_Completed()) finish(AT_TARGET);
        else if (!AutoPick_Active()) finish(PICK_FAILED);
        return;
    }
    if (route.state == RIGHT_PICK || route.state == FIFTH_PICK) {
        bool was_placing = AutoPick_Placing();
        AutoPick_Process(elapsed);
        if (route.state == FIFTH_PICK) {
            /* 闭爪稳定转入抬升的这一个周期启动底盘。转完回到此处只等机械臂收尾。 */
            if (!was_placing && AutoPick_Placing()) {
                LineFollow_BeginRelativeTurn(90.0f);
                route.segment_ms = route.settle_ms = now;
                route.state = FIFTH_TURN_LEFT;
            } else if (AutoPick_Completed()) {
                /* 预识别已在运行。转向停稳且 HOME1 到位后才允许几何对准。 */
                route.state = PLACE_FRAME;
                AutoPick_StartFramePlacement();
                if (!AutoPick_Active()) finish(PICK_FAILED);
            } else if (!AutoPick_Active()) finish(PICK_FAILED);
        }
        return;
    }
    /* 夹紧后的机械臂每周期推进一次，返回、找线、循迹和停车均可同时执行。 */
    if (AutoPick_Placing()) {
        AutoPick_Process(elapsed);
        if (!AutoPick_Active() && !AutoPick_Completed()) { finish(PICK_FAILED); return; }
    }
    if (turning) {
        turn_at_fifth(now, elapsed, gyro.dps[2] - route.bias);
        return;
    }
    if (off_route()) {
        bool fresh = sample.sequence != route.line_seq;
        route.line_seq = sample.sequence;
        process_detour(now, sample.black_mask, fresh, elapsed);
        return;
    }
    if (route.state == SETTLING || route.state == BRAKE_CONFIRM) {
        bool fresh = sample.sequence != route.line_seq;
        route.line_seq = sample.sequence;
        process_station_stop(now, line, fresh);
        return;
    }
    if (!Motor_IsActive()) {
        finish(DRIVE_FAULT);
        return;
    }
    bool first_segment = route.start_position != FROM_TRIAL_CROSS &&
                         (route.stations_seen == 0 || (route.state == APPROACH && route.stations_seen == 1));
    float since_marker = LineFollow_ForwardMm() - route.last_marker_mm;
    if (now - route.segment_ms >= (first_segment ? FIRST_SEGMENT_MS : NEXT_SEGMENT_MS) ||
        LineFollow_DistanceMm() - route.segment_travel_mm >= (first_segment ? 760.0f : 850.0f) ||
        (first_segment && route.stations_seen == 0 && LineFollow_ForwardMm() > 550.0f) ||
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
        if (route.state == BRAKE_CONFIRM) return;
    }
    if (route.state == APPROACH) {
        if (!line.cross || time_to_brake(LineFollow_ForwardMm(), fmaxf(0, LineFollow_ForwardSpeedMmS()))) {
            brake_at_marker(now, SETTLING);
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
    if (line.count == 0) {
        /* 只在原来的丢线窗口内回找。末次窄线偏向明确才继续侧移。 */
        bool edge_seen = fabsf(route.line_offset) >= 1.5f;
        if (!LineFollow_Drive(0, route.line_offset, edge_seen, elapsed)) finish(DRIVE_FAULT);
        return;
    }
    bool slow = !line.normal || route.state == APPROACH;
    float speed = slow ? 42.0f : route.state == CURVE ? curve_base_mm_s : straight_base_mm_s;
    /* 宽线的重心不能用来横移；车头参考仍是起步航向。 */
    float cap = slow ? entry_mm_s : station_speed_limit(since_marker, fmaxf(0, LineFollow_ForwardSpeedMmS()));
    if (!LineFollow_DriveLimited(speed, route.line_offset, !slow, elapsed, cap))
        finish(DRIVE_FAULT);
}
