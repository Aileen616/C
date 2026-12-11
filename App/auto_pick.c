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
    BIN1_BASE = 96, BIN2_BASE = 85, CARRY_B = 78, CARRY_C = 45,
    OPEN = 0, CLOSED = 50,
    /* 车前后对应图像横轴，与 K230 的 WINDOW_U 同步。 */
    FORE_WINDOW_PX = 16, SIDE_WINDOW_PX = 16, FIFTH_FORE_REENTER_PX = 24, BRAKE_MS = 220,
    UNCOVER_STEP_MM = 6, STEP_TIMEOUT_MS = 1800, MAX_TRAVEL_MM = 300,
    FIFTH_FINE_WINDOW_PX = 32, FIFTH_FINE_EXTRA_MM = 60, FIFTH_NO_GAIN_MM = 18,
    ALIGN_TIMEOUT_MS = 25000, SERVO_SETTLE_MS = 350,
    BIN_SETTLE_MS = 300, BIN_OPEN_HOLD_MS = 300,
    ARM_TRAVEL_TIMEOUT_MS = 8000 - SERVO_SETTLE_MS
};
typedef enum { IDLE, ALIGN, UNCOVER, LOWER, CLOSE, LIFT, TURN_TO_BIN, RELEASE,
               TURN_TO_HOME, SET_HOME, DONE, FAILED } Phase;
typedef enum { FORE_AFT, LEFT_RIGHT } AlignAxis;
typedef struct {
    Phase phase;
    PickSide side;
    PickFinish finish;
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
} PickJob;
static PickJob job;

bool AutoPick_Active(void) { return job.phase >= ALIGN && job.phase <= SET_HOME; }
bool AutoPick_Placing(void) { return job.phase >= LIFT && job.phase <= SET_HOME; }
bool AutoPick_Completed(void) { return job.phase == DONE; }
bool AutoPick_Observing(void) { return job.phase == ALIGN || job.phase == UNCOVER; }
unsigned AutoPick_StableFrames(void) { return job.stable; }
bool AutoPick_LastAlignment(int16_t *du, int16_t *dv)
{
    if (job.phase < LOWER || job.phase > DONE) return false;
    *du = job.last_pixel.du;
    *dv = job.last_pixel.dv;
    return true;
}
const char *AutoPick_Status(void) { return job.status; }
bool AutoPick_CanReturn(void) { return job.phase == FAILED && job.retryable; }

int AutoPick_FormatTrace(char *out, unsigned size, uint32_t now)
{
    if (!job.status) return 0;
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

void AutoPick_Start(PickSide side, PickFinish finish, K230PickMode vision)
{
    if (AutoPick_Active()) return;
    Motor_Stop();
    if (!ArmServo_AtPose(pick_base(side), ARM_HOME_SHOULDER, ARM_HOME_ELBOW, ARM_HOME_GRIP)) {
        K230_SetPickMode(K230_PICK_OFF);
        job = (PickJob){ .phase = FAILED, .status = side == PICK_RIGHT ? "CHECK HOME" : "CHECK HOME2" };
        return;
    }
    uint32_t now = HAL_GetTick();
    job = (PickJob){ .phase = ALIGN, .side = side, .finish = finish, .status = "WAIT BLOCK", .align_since = now,
                     .fifth = vision == K230_PICK_FIFTH,
                     .started = now, .first_drive_ms = -1, .center_wait_ms = -1,
                     .braked = now - BRAKE_MS, .start_travel = LineFollow_PlanarMm() };
    K230_SetPickMode(vision);
    job.capture_requested = request_settled_capture();
}

static void pose(Phase phase, int a, int b, int c, int d, const char *status, uint32_t now)
{
    if (!ArmServo_SetPose(a, b, c, d, 0)) { fail("ARM ERROR"); return; }
    job.phase = phase;
    job.status = status;
    job.since = now;
    job.settling = false;
}

static void brake(uint32_t now)
{
    if (!job.moving) return;
    Motor_Stop();
    job.moving = false;
    job.braked = now;
    job.stable = 0;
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
    if (!LineFollow_DriveMap(forward, left, elapsed)) fail("DRIVE FAULT");
}

/* 视觉外环先启用比例项。输出是目标轮速混控前的车身速度（mm/s），
 * 增益调响应快慢，不依赖像素到实际位移的标定。下限用于克服重车静摩擦。 */
static float pixel_speed(int error, AlignAxis axis)
{
    const float pixels = (float)abs(error);
    /* 近窗时横移使用较高的起步速度；远端沿用同一比例曲线。 */
    const float min_mm_s = axis == LEFT_RIGHT ? 40.0f : 32.0f;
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
    /* K230 的 P1 像素轴和 O2 提示以右侧安装姿态解释。云台转 180° 后两轴同时反号：
     * 左侧时，画面上、下、左、右分别对应车左、右、后、前。 */
    const float camera_sign = job.side == PICK_RIGHT ? 1.0f : -1.0f;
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
            if (now - job.since >= STEP_TIMEOUT_MS || progress < -3.0f) { fail("ENC STEP FAIL"); return; }
        }
        drive(24.0f * forward, 24.0f * left, now, elapsed);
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
    K230_SetPickMode(job.finish == FINAL_DROP_HOME1 ? K230_DROP_SCAN : K230_PICK_OFF);
    pose(LOWER, pick_base(job.side), PICK_B, PICK_C, OPEN, "PICK LOWER", now);
}

void AutoPick_Process(uint32_t elapsed)
{
    uint32_t now = HAL_GetTick();
    if (!AutoPick_Active()) return;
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
        const uint8_t bin_base = job.side == PICK_RIGHT ? BIN1_BASE : BIN2_BASE;
        const bool home1 = job.finish != READY_AT_HOME2;
        const uint8_t home_base = home1 ? ARM_HOME_BASE : ARM_HOME2_BASE;
        uint32_t hold_ms = SERVO_SETTLE_MS;
        bool at_pose;
        if (job.phase == TURN_TO_BIN || job.phase == RELEASE) {
            bool opening = job.phase == RELEASE;
            at_pose = ArmServo_AtPose(bin_base, CARRY_B, CARRY_C, opening ? OPEN : CLOSED);
            hold_ms = opening ? BIN_OPEN_HOLD_MS : BIN_SETTLE_MS;
            if (opening) job.status = at_pose ? "BIN OPEN HOLD" : "BIN RELEASE";
            else if (at_pose) job.status = job.side == PICK_RIGHT ? "BIN HOLD 96" : "BIN HOLD 85";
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
        if (job.phase == LOWER) pose(CLOSE, pick_base(job.side), PICK_B, PICK_C, CLOSED, "PICK CLOSE", now);
        else if (job.phase == CLOSE) pose(LIFT, pick_base(job.side), CARRY_B, CARRY_C, CLOSED, "PICK LIFT", now);
        else if (job.phase == LIFT) {
            pose(TURN_TO_BIN, bin_base, CARRY_B, CARRY_C, CLOSED, "TURN TO BIN", now);
            if (job.phase == TURN_TO_BIN && job.finish != FINAL_DROP_HOME1) K230_SetPickMode(K230_PICK_DROP);
        } else if (job.phase == TURN_TO_BIN) pose(RELEASE, bin_base, CARRY_B, CARRY_C, OPEN, "BIN RELEASE", now);
        else if (job.phase == RELEASE)
            pose(TURN_TO_HOME, home_base, CARRY_B, CARRY_C, OPEN,
                 home1 ? "TURN TO HOME1" : "TURN TO HOME2", now);
        else if (job.phase == TURN_TO_HOME)
            pose(SET_HOME, home_base, ARM_HOME_SHOULDER, ARM_HOME_ELBOW, ARM_HOME_GRIP,
                 home1 ? "SET HOME1" : "SET HOME2", now);
        else {
            job.phase = DONE;
            job.status = home1 ? "HOME1 READY" : "HOME2 READY";
            if (job.finish == FINAL_DROP_HOME1) K230_SetPickMode(K230_DROP_HOME1);
            else if (K230_InDropMode()) K230_SetPickMode(K230_PICK_OFF);
        }
    }
}
