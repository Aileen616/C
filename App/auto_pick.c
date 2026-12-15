#include "auto_pick.h"
#include "arm_servo.h"
#include "k230.h"
#include "line_follow.h"
#include "main.h"
#include "motor.h"
#include <math.h>
#include <stdio.h>
#include <stdlib.h>

enum {
    PICK_B = 160, PICK_C = 110,
    FRAME_CLEAR_B = 78, FRAME_CLEAR_C = 45,
    OPEN = 0, CLOSED = 54,
    /* 车前后对应图像横轴，与 K230 的 WINDOW_U 同步。 */
    FORE_WINDOW_PX = 16, SIDE_WINDOW_PX = 16, FIFTH_FORE_REENTER_PX = 24, BRAKE_MS = 220,
    UNCOVER_STEP_MM = 6, STEP_TIMEOUT_MS = 1800, FIFTH_STEP_TIMEOUT_MS = 2400, MAX_TRAVEL_MM = 300,
    FIFTH_FINE_WINDOW_PX = 32, FIFTH_FINE_EXTRA_MM = 60, FIFTH_NO_GAIN_MM = 18,
    ALIGN_TIMEOUT_MS = 25000, SERVO_SETTLE_MS = 350,
    BIN_SETTLE_MS = 300, BIN_OPEN_HOLD_MS = 300,
    ARM_TRAVEL_TIMEOUT_MS = 8000 - SERVO_SETTLE_MS,
    /* 存放区的横向窗口与 K230 屏幕两条标线一致。取块阶段仍用原限制。 */
    FRAME_CENTER_U = 320, FRAME_WINDOW_PX = 10, FRAME_GOAL = 78, FRAME_TOLERANCE = 2,
    FRAME_TIMEOUT_MS = 50000, FRAME_TRAVEL_MM = 600, FRAME_HOLD_MM = 3
};
typedef enum { IDLE, ALIGN, UNCOVER, LOWER, CLOSE, LIFT, TURN_TO_BIN, RELEASE,
               TURN_TO_HOME, SET_HOME, FRAME_ALIGN, FRAME_ARM, DONE, FAILED } Phase;
typedef enum { FORE_AFT, LEFT_RIGHT } AlignAxis;
typedef struct {
    Phase phase;
    PickStop stop;
    AlignAxis axis;
    const char *status;
    uint32_t align_since, since, braked, settled;
    uint32_t started;
    int32_t first_drive_ms, center_wait_ms;
    bool capture_requested;
    bool fifth, lateral_started;
    bool settling, moving, have_frame, retryable;
    uint16_t seq;
    unsigned stable, moves;
    uint8_t color;
    MotorDirection direction;
    float start_travel, move_start, moved_mm;
    float fine_progress_mm;
    int fine_error_px;
    RoutePosition segment_start, uncover_start;
    K230PickPixel last_pixel;
    bool frame_job;
    unsigned frame_step;
    K230DropAlignment frame;
} PickJob;
static PickJob job;

bool AutoPick_Active(void) { return job.phase >= ALIGN && job.phase <= FRAME_ARM; }
bool AutoPick_AligningFrame(void) { return job.phase == FRAME_ALIGN; }
bool AutoPick_Placing(void) { return job.phase >= LIFT && job.phase <= SET_HOME; }
bool AutoPick_Completed(void) { return job.phase == DONE; }
bool AutoPick_Observing(void) { return job.phase == ALIGN || job.phase == UNCOVER; }
unsigned AutoPick_StableFrames(void) { return job.stable; }
bool AutoPick_LastAlignment(int16_t *du, int16_t *dv)
{
    if (job.frame_job || job.phase < LOWER || job.phase > DONE) return false;
    *du = job.last_pixel.du;
    *dv = job.last_pixel.dv;
    return true;
}
const char *AutoPick_Status(void) { return job.status; }
bool AutoPick_CanReturn(void) { return job.phase == FAILED && job.retryable; }

int AutoPick_FormatTrace(char *out, unsigned size, uint32_t now)
{
    if (!job.status) return 0;
    if (job.frame_job)
        return snprintf(out, size, "H7D1,%lu,%s,%u,%c,%u,%u,%u,%u\n",
            (unsigned long)now, job.status, (unsigned)job.frame.sequence,
            job.frame.edge ? job.frame.edge : '-', (unsigned)job.frame.u,
            (unsigned)job.frame.visible_percent, job.stable, job.frame_step);
    /* 保留 H7V1 字段。像素闭环没有预设毫米目标，仅遮挡前移报告定长目标。 */
    int goal = job.phase == UNCOVER ? 10 * UNCOVER_STEP_MM : 0;
    if (job.phase != IDLE && job.started && (now / 20U) % 10U == 0U)
        return snprintf(out, size, "H7L1,%lu,%lu,%ld,%ld\n", (unsigned long)now,
            (unsigned long)job.started, (long)job.first_drive_ms, (long)job.center_wait_ms);
    return snprintf(out, size, "H7V1,%lu,%s,%u,%d,%d,%u,%u,%u,%d,%d\n",
        (unsigned long)now, job.status, (unsigned)job.last_pixel.sequence,
        (int)job.last_pixel.du, (int)job.last_pixel.dv, job.stable, job.moves,
        (unsigned)job.direction, goal, (int)lroundf(job.moved_mm * 10));
}

static void fail(const char *reason)
{
    Motor_Stop();
    K230_SetPickMode(K230_PICK_OFF);
    ArmServo_Hold();
    job.phase = FAILED;
    job.status = reason;
}

void AutoPick_Cancel(void)
{
    if (AutoPick_Active()) fail("PICK STOP");
    else K230_SetPickMode(K230_PICK_OFF);
}

static void vision_failed(const char *reason)
{
    fail(reason);
    job.retryable = true;
}

static uint8_t pick_base(PickSide side)
{
    return side == PICK_RIGHT ? ARM_HOME_BASE : ARM_HOME2_BASE;
}

void AutoPick_PrepareVision(K230PickMode vision)
{
    if (!AutoPick_Active() || job.phase == TURN_TO_HOME || job.phase == SET_HOME)
        K230_SetPickMode(vision);
}

static bool request_settled_capture(void)
{
    if (!LineFollow_WheelsStill(BRAKE_MS)) return false;
    K230_BeginPickFrames();
    return true;
}

void AutoPick_Start(PickStop stop, K230PickMode vision)
{
    if (AutoPick_Active()) return;
    Motor_Stop();
    if (!ArmServo_AtPose(pick_base(stop.side), ARM_HOME_SHOULDER, ARM_HOME_ELBOW, ARM_HOME_GRIP)) {
        K230_SetPickMode(K230_PICK_OFF);
        job = (PickJob){ .phase = FAILED, .status = stop.side == PICK_RIGHT ? "CHECK HOME" : "CHECK HOME2" };
        return;
    }
    uint32_t now = HAL_GetTick();
    job = (PickJob){ .phase = ALIGN, .stop = stop, .status = "WAIT BLOCK", .align_since = now,
                     .fifth = vision == K230_PICK_FIFTH,
                     .started = now, .first_drive_ms = -1, .center_wait_ms = -1,
                     .braked = now - BRAKE_MS, .start_travel = LineFollow_PlanarMm() };
    K230_SetPickMode(vision);
    job.capture_requested = request_settled_capture();
}

static void begin_pose(Phase phase, bool accepted, const char *status, uint32_t now)
{
    if (!accepted) { fail("ARM ERROR"); return; }
    job.phase = phase;
    job.status = status;
    job.since = now;
    job.settling = false;
}

static void pose(Phase phase, int a, int b, int c, int d, uint16_t move_ms, const char *status, uint32_t now)
{
    begin_pose(phase, ArmServo_SetBlockPose(a, b, c, d, move_ms), status, now);
}

static void brake(uint32_t now)
{
    if (!job.moving) return;
    Motor_Stop();
    job.moving = false;
    job.braked = now;
    job.stable = 0;
    if (job.phase == FRAME_ALIGN) job.capture_requested = false;
}

static bool settled_frame(uint32_t now, const K230PickPixel *p)
{
    /* 轮停稳且观测来自刹车等待之后，停车之前缓存的图像不能触发下一个动作。 */
    uint32_t parked = now - job.braked;
    return parked >= BRAKE_MS && LineFollow_WheelsStill(BRAKE_MS) &&
           now - p->received_ms <= parked - BRAKE_MS;
}

static void drive(float forward, float left, uint32_t now, uint32_t elapsed)
{
    MotorDirection dir = forward > 0 ? MOTOR_FORWARD : forward < 0 ? MOTOR_BACKWARD :
                         left > 0 ? MOTOR_LEFT : MOTOR_RIGHT;
    if (job.moving && dir != job.direction) {
        brake(now);
        return;
    }
    RoutePosition pos = LineFollow_Position();
    if (!job.moving) {
        LineFollow_PrepareRestart();
        job.move_start = LineFollow_PlanarMm();
        job.segment_start = pos;
        job.moved_mm = 0;
        if (!job.moves) job.first_drive_ms = (int32_t)(now - job.started);
        ++job.moves;
    }
    job.direction = dir;
    job.moving = true;
    job.stable = 0;
    /* 单轴视觉步进：用里程抑制垂直于指令方向的侧漂，IMU 维持起步航向。 */
    if (forward != 0)
        left = fminf(12, fmaxf(-12, 2 * (job.segment_start.left - pos.left)));
    else
        forward = fminf(12, fmaxf(-12, 2 * (job.segment_start.forward - pos.forward)));
    bool ok;
    if (job.phase == FRAME_ALIGN) ok = LineFollow_DriveFrame(forward, left, elapsed);
    else if (job.fifth) ok = LineFollow_DriveFifthPick(forward, left, elapsed);
    else ok = LineFollow_DriveMap(forward, left, elapsed);
    if (!ok) fail("DRIVE FAULT");
}

/* 视觉外环先启用比例项。输出是目标轮速混控前的车身速度（mm/s），
 * 增益调响应快慢，不依赖像素到实际位移的标定。下限用于克服重车静摩擦。 */
static float pixel_speed(int error, AlignAxis axis)
{
    const float pixels = (float)abs(error);
    /* 第五站取块时已载重。只抬高近窗起步速度，放框任务另起 job。 */
    const float min_mm_s = job.fifth ? (axis == LEFT_RIGHT ? 50.0f : 40.0f)
                                    : (axis == LEFT_RIGHT ? 40.0f : 32.0f);
    float speed = 0.65f * pixels + 1.15f * fmaxf(0.0f, pixels - 40.0f);
    speed = fminf(120.0f, fmaxf(min_mm_s, speed));
    /* 返回与像素偏差反号的速度，调用处按相机安装方向映射。 */
    return error < 0 ? speed : -speed;
}

static void observe(uint32_t now, uint32_t elapsed)
{
    K230PickPixel p = {0};
    K230State view = K230_GetPickObservation(&p);
    if (now - p.received_ms > AUTO_PICK_FRESH_MS) view = K230_NO_TARGET;
    if (view == K230_PICK_PIXEL) job.last_pixel = p;
    float travel = LineFollow_PlanarMm() - job.start_travel;
    bool fine = travel > MAX_TRAVEL_MM;
    if (fine && (!job.fifth || travel >= MAX_TRAVEL_MM + FIFTH_FINE_EXTRA_MM || view == K230_OCCLUDED)) {
        vision_failed("MOVE LIMIT");
        return;
    }
    if (job.moving) job.moved_mm = LineFollow_PlanarMm() - job.move_start;
    if (view != K230_PICK_PIXEL && view != K230_OCCLUDED) {
        brake(now);
        job.phase = ALIGN;
        if (!job.fifth) job.axis = FORE_AFT;
        job.stable = 0;
        job.have_frame = false;
        job.status = "WAIT BLOCK";
        return;
    }
    bool new_frame = !job.have_frame || p.sequence != job.seq;
    if (new_frame && (!job.have_frame || (uint16_t)(p.sequence - job.seq) != 1)) job.stable = 0;
    job.have_frame = true;
    job.seq = p.sequence;

    /* 第五站转向后进场路程较长。超过常规里程后只允许有完整近窗目标的微调。 */
    if (fine) {
        int du = abs(p.du), dv = abs(p.dv);
        int error = du > dv ? du : dv;
        if (error > FIFTH_FINE_WINDOW_PX) { vision_failed("MOVE LIMIT"); return; }
        if (job.fine_progress_mm == 0.0f || (new_frame && (p.inside || error + 2 <= job.fine_error_px))) {
            job.fine_progress_mm = travel;
            job.fine_error_px = error;
        } else if (!p.inside && travel - job.fine_progress_mm >= FIFTH_NO_GAIN_MM) {
            vision_failed("NO ALIGN GAIN");
            return;
        }
    }

    if (p.color && job.color && p.color != job.color) { vision_failed("BLOCK CHANGED"); return; }
    if (p.color) job.color = p.color;
    /* K230 的 P1 像素轴和 O2 提示以右侧安装姿态解释。切到左侧后两轴同时反号：
     * 左侧时，画面上、下、左、右分别对应车左、右、后、前。 */
    const float camera_sign = job.stop.side == PICK_RIGHT ? 1.0f : -1.0f;
    if (view == K230_OCCLUDED) {
        /* 按可见部分提示移动，停车后用新帧决定下一步。 */
        job.stable = 0;
        if (!job.fifth) job.axis = FORE_AFT;
        if (job.phase != UNCOVER) {
            brake(now);
            job.phase = UNCOVER;
        }
        float forward = camera_sign * ((p.uncover == 'F') - (p.uncover == 'B'));
        float left = camera_sign * ((p.uncover == 'L') - (p.uncover == 'R'));
        job.status = left > 0 ? "OCCL LEFT" : left < 0 ? "OCCL RIGHT" :
                     forward > 0 ? "OCCL FORWARD" : "OCCL BACK";
        RoutePosition here = LineFollow_Position();
        if (!job.moving) {
            if (!new_frame || !settled_frame(now, &p)) return;
            job.since = now;
            job.uncover_start = here;
        } else {
            float progress = (here.forward - job.uncover_start.forward) * forward
                           + (here.left - job.uncover_start.left) * left;
            if (progress >= UNCOVER_STEP_MM) { brake(now); return; }
            uint32_t timeout = job.fifth ? FIFTH_STEP_TIMEOUT_MS : STEP_TIMEOUT_MS;
            if (now - job.since >= timeout || progress < -3.0f) { fail("ENC STEP FAIL"); return; }
        }
        float speed = job.fifth ? 45.0f : 24.0f;
        drive(speed * forward, speed * left, now, elapsed);
        return;
    }

    if (job.phase == UNCOVER) {
        brake(now);
        job.phase = ALIGN;
    }
    if (!job.moving && !settled_frame(now, &p)) {
        job.stable = 0;
        return;
    }

    /* 第五站横移期间留回差，只有明显纵向漂移才重新进入前后对中。 */
    int fore_limit = job.fifth && job.axis == LEFT_RIGHT ? FIFTH_FORE_REENTER_PX : FORE_WINDOW_PX;
    if (abs(p.du) > fore_limit) {
        job.axis = FORE_AFT;
        job.status = "ALIGN F/B";
        drive(camera_sign * pixel_speed(p.du, FORE_AFT), 0, now, elapsed);
        return;
    }
    if (job.axis == FORE_AFT) {
        if (job.fifth) {
            job.axis = LEFT_RIGHT;
            if (!job.lateral_started) {
                job.align_since = now;
                job.lateral_started = true;
            }
        }
        brake(now);
        if (!settled_frame(now, &p)) return;
        job.axis = LEFT_RIGHT;
    }
    if (!p.inside) {
        /* 左右已入窗时补齐剩余的前后误差，沿用横移计时和严格的夹取窗口。 */
        if (job.fifth && abs(p.dv) <= SIDE_WINDOW_PX && abs(p.du) > FORE_WINDOW_PX) {
            job.status = "ALIGN F/B";
            drive(camera_sign * pixel_speed(p.du, FORE_AFT), 0, now, elapsed);
            return;
        }
        job.status = "ALIGN L/R";
        drive(0, -camera_sign * pixel_speed(p.dv, LEFT_RIGHT), now, elapsed);
        return;
    }
    brake(now);
    job.status = "CHECK CENTER";
    if (!new_frame || !settled_frame(now, &p)) return;
    if (++job.stable < AUTO_PICK_READY_FRAMES) return;
    job.center_wait_ms = (int32_t)(now - (job.moves ? job.braked : job.started));
    K230_SetPickMode(job.stop.finish == FINAL_DROP_HOME1 ? K230_DROP_SCAN : K230_PICK_OFF);
    pose(LOWER, pick_base(job.stop.side), PICK_B, PICK_C, OPEN, 0, "PICK LOWER", now);
}

/* 抓整框与抓物块的夹紧角不同。先抬肩、再转台，带载下放完成后单独松爪。 */
typedef struct {
    uint8_t a, b, c, d;
    uint16_t hold_ms;
    bool carry_turn;
    const char *status;
} FramePose;
#define ANGLE_TEXT_INNER(value) #value
#define ANGLE_TEXT(value) ANGLE_TEXT_INNER(value)
static const FramePose frame_path[] = {
    {ARM_HOME_BASE, FRAME_CLEAR_B, FRAME_CLEAR_C, 0, 350, false, "FRAME CLEAR"},
    {           92, FRAME_CLEAR_B, FRAME_CLEAR_C, 0, 350, false, "FRAME TURN 92"},
    {           92,      90,      36,  0, 350, false, "FRAME LOWER"},
    {           92,      90,      36, 80, 500, false, "FRAME GRIP"},
    {           92,      70,      36, 80, 500, false, "FRAME LIFT"},
    {ARM_HOME_BASE,      70,      36, 80, 500, true,  "FRAME TURN " ANGLE_TEXT(ARM_HOME_BASE)},
    {ARM_HOME_BASE,     135,      86, 80, 500, false, "FRAME SET DOWN"},
    {ARM_HOME_BASE,     135,      86,  0, 350, false, "FRAME RELEASE"}
};

void AutoPick_StartFramePlacement(void)
{
    if (!AutoPick_Completed() || job.stop.finish != FINAL_DROP_HOME1 || !ArmServo_AtHome()) {
        fail("CHECK HOME1");
        return;
    }
    Motor_Stop();
    /* 左转和 HOME1 均已完成。以此刻实际车头方向建系，换向和重新采图时不重置。 */
    LineFollow_BeginRelativeTurn(0.0f);
    uint32_t now = HAL_GetTick();
    job = (PickJob){.phase = FRAME_ALIGN, .frame_job = true, .status = "WAIT FRAME",
                    .started = now, .braked = now, .start_travel = LineFollow_PlanarMm()};
    K230_SetPickMode(K230_DROP_ALIGN);
}

static void next_frame_pose(uint32_t now)
{
    const FramePose *p = &frame_path[job.frame_step++];
    bool accepted = p->carry_turn ? ArmServo_SetFrameCarryPose(p->a, p->b, p->c, p->d)
                                  : ArmServo_SetPose(p->a, p->b, p->c, p->d, 0);
    begin_pose(FRAME_ARM, accepted, p->status, now);
}

static void process_frame_arm(uint32_t now)
{
    const FramePose *p = &frame_path[job.frame_step - 1];
    /* 带载转台会使车轮轻微晃动。锁定后监测实际偏移，避免单个编码器跳数中断夹持。 */
    RoutePosition here = LineFollow_Position();
    float dx = here.forward - job.segment_start.forward, dy = here.left - job.segment_start.left;
    if (Motor_IsActive() || dx*dx + dy*dy > FRAME_HOLD_MM * FRAME_HOLD_MM) {
        fail("FRAME MOVED");
        return;
    }
    if (now - job.since > (uint32_t)ARM_TRAVEL_TIMEOUT_MS + p->hold_ms) { fail("ARM TIMEOUT"); return; }
    bool grip_changed = job.frame_step > 1 && p->d != p[-1].d;
    bool at_pose = grip_changed ? ArmServo_AtGripPose(p->a, p->b, p->c, p->d)
                                : ArmServo_AtPose(p->a, p->b, p->c, p->d);
    if (!at_pose) {
        job.settling = false;
        return;
    }
    if (!job.settling) { job.settled = now; job.settling = true; }
    if (now - job.settled < p->hold_ms) return;
    if (job.frame_step < sizeof(frame_path) / sizeof(frame_path[0])) next_frame_pose(now);
    else {
        job.phase = DONE;
        job.status = "FRAME PLACED";
    }
}

/* HOME1 图像左对应车前，图像下对应车左。先找回完整宽度并前后对中。
 * 下沿出画太多时往左找回，太少时继续右移，目标为 78% 而非完整框。 */
static void align_frame(uint32_t now, uint32_t elapsed)
{
    if (!ArmServo_AtHome()) { fail("CHECK HOME1"); return; }
    if (now - job.started >= FRAME_TIMEOUT_MS) { fail("FRAME TIMEOUT"); return; }
    if (LineFollow_PlanarMm() - job.start_travel >= FRAME_TRAVEL_MM) { fail("FRAME LIMIT"); return; }
    if (!job.capture_requested) {
        if (now - job.braked < BRAKE_MS || !request_settled_capture()) return;
        job.capture_requested = true;
        job.have_frame = false;
        job.status = "WAIT FRAME";
        return;
    }
    K230DropAlignment p;
    if (!K230_GetDropAlignment(&p) || now - p.received_ms > FRAME_FRESH_MS) {
        brake(now);
        job.stable = 0;
        job.have_frame = false;
        job.status = "WAIT FRAME";
        return;
    }
    bool fresh = !job.have_frame || p.sequence != job.frame.sequence;
    if (fresh && (!job.have_frame || (uint16_t)(p.sequence - job.frame.sequence) != 1 ||
                  p.received_ms - job.frame.received_ms > FRAME_FRESH_MS))
        job.stable = 0;
    job.have_frame = true;
    job.frame = p;
    int du = (int)p.u - FRAME_CENTER_U;
    int error = (int)p.visible_percent - FRAME_GOAL;
    float forward = 0, left = 0;
    bool fine = false;
    if (p.edge == 'L' || p.edge == 'R') {
        forward = p.edge == 'L' ? 55 : -55;
    } else if (p.edge == 'S') {
        left = 50;
    } else if (abs(du) > FRAME_WINDOW_PX) {
        forward = fmaxf(-75, fminf(75, pixel_speed(du, FORE_AFT)));
        fine = abs(du) <= FRAME_WINDOW_PX + 10;
    } else if (p.edge == 'T' || p.edge == 'F') {
        left = -60;
    } else if (p.edge == 'B' && abs(error) > FRAME_TOLERANCE) {
        float speed = fminf(70, fmaxf(40, 3.0f * abs(error)));
        left = error > 0 ? -speed : speed;
        fine = abs(error) <= 6;
    } else if (p.edge == 'B') {
        job.status = "CHECK FRAME";
        if (job.moving) { brake(now); return; }
        if (Motor_IsActive() || !LineFollow_WheelsStill(BRAKE_MS)) {
            job.stable = 0;
            job.capture_requested = false;
            return;
        }
        if (!fresh || ++job.stable < FRAME_READY_FRAMES) return;
        Motor_Stop();
        job.segment_start = LineFollow_Position();
        K230_ShowDropStatus("FRAME LOCKED");
        next_frame_pose(now);
        return;
    } else {
        fail("FRAME DATA");
        return;
    }
    job.stable = 0;
    job.status = forward > 0 ? "FRAME FORWARD" : forward < 0 ? "FRAME BACK" :
                 left > 0 ? "FRAME LEFT" : "FRAME RIGHT";
    /* 近窗停止连续滑行，每次小步后用停稳后的新采图标记复核。 */
    if (job.moving && fine && LineFollow_PlanarMm() - job.move_start >= 2.0f) {
        brake(now);
        return;
    }
    drive(forward, left, now, elapsed);
}

void AutoPick_Process(uint32_t elapsed)
{
    uint32_t now = HAL_GetTick();
    if (!AutoPick_Active()) return;
    if (job.phase == FRAME_ALIGN) { align_frame(now, elapsed); return; }
    if (job.phase == FRAME_ARM) { process_frame_arm(now); return; }
    if (job.phase == ALIGN || job.phase == UNCOVER) {
        if (now - job.align_since > ALIGN_TIMEOUT_MS) {
            vision_failed(job.lateral_started ? "L/R TIMEOUT" : "ALIGN TIMEOUT");
            return;
        }
        if (!job.capture_requested) {
            job.capture_requested = request_settled_capture();
            if (!job.capture_requested) return;
        }
        observe(now, elapsed);
    } else {
        const uint8_t base = pick_base(job.stop.side), bin_base = job.stop.bin_base;
        const uint8_t b = job.stop.shoulder, c = job.stop.elbow;
        const bool home1 = job.stop.finish != READY_AT_HOME2;
        const uint8_t home_base = home1 ? ARM_HOME_BASE : ARM_HOME2_BASE;
        uint32_t hold_ms = SERVO_SETTLE_MS;
        bool at_pose;
        if (job.phase == CLOSE) {
            at_pose = ArmServo_AtGripPose(base, PICK_B, PICK_C, CLOSED);
        } else if (job.phase == TURN_TO_BIN || job.phase == RELEASE) {
            bool opening = job.phase == RELEASE;
            at_pose = opening ? ArmServo_AtGripPose(bin_base, b, c, OPEN)
                              : ArmServo_AtPose(bin_base, b, c, CLOSED);
            hold_ms = opening ? BIN_OPEN_HOLD_MS : BIN_SETTLE_MS;
            if (opening) job.status = at_pose ? "BIN OPEN HOLD" : "BIN RELEASE";
            else if (at_pose) job.status = job.stop.bin_status;
            else job.status = "TURN TO BIN";
        } else if (job.phase == SET_HOME) {
            at_pose = ArmServo_AtPose(home_base, ARM_HOME_SHOULDER, ARM_HOME_ELBOW, ARM_HOME_GRIP);
        } else {
            at_pose = ArmServo_AtTarget();
        }
        if (now - job.since > ARM_TRAVEL_TIMEOUT_MS + hold_ms) { fail("ARM TIMEOUT"); return; }
        if (!at_pose) {
            job.settling = false;
            return;
        }
        if (!job.settling) { job.settled = now; job.settling = true; }
        if (now - job.settled < hold_ms) return;
        if (job.phase == LOWER) pose(CLOSE, base, PICK_B, PICK_C, CLOSED, 0, "PICK CLOSE", now);
        else if (job.phase == CLOSE) pose(LIFT, base, b, c, CLOSED, job.stop.lift_ms, "PICK LIFT", now);
        else if (job.phase == LIFT) {
            pose(TURN_TO_BIN, bin_base, b, c, CLOSED, job.stop.bin_ms, "TURN TO BIN", now);
            if (job.phase == TURN_TO_BIN && job.stop.finish != FINAL_DROP_HOME1) K230_SetPickMode(K230_PICK_DROP);
        } else if (job.phase == TURN_TO_BIN) pose(RELEASE, bin_base, b, c, OPEN, 0, "BIN RELEASE", now);
        else if (job.phase == RELEASE)
            pose(TURN_TO_HOME, home_base, b, c, OPEN, job.stop.return_ms,
                 home1 ? "TURN TO HOME1" : "TURN TO HOME2", now);
        else if (job.phase == TURN_TO_HOME)
            pose(SET_HOME, home_base, ARM_HOME_SHOULDER, ARM_HOME_ELBOW, ARM_HOME_GRIP, job.stop.home_ms,
                 home1 ? "SET HOME1" : "SET HOME2", now);
        else {
            job.phase = DONE;
            job.status = home1 ? "HOME1 READY" : "HOME2 READY";
            if (job.stop.finish == FINAL_DROP_HOME1) K230_SetPickMode(K230_DROP_HOME1);
            else if (K230_InDropMode()) K230_SetPickMode(K230_PICK_OFF);
        }
    }
}
