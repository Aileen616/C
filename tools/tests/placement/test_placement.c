/* gcc -std=c11 -Wall -Wextra -Werror -Itools/tests/placement -IApp tools/tests/placement/test_placement.c App/auto_pick.c App/arm_servo.c -lm -o build/tests/placement.exe */
#include <assert.h>
#include <string.h>
#include "tim.h"
#include "../../../App/k230.c"
#include "../../../App/station_route.c"

static TIM_TypeDef timer15 = {TIM_CR1_CEN, TIM_CCER_CC2E, TIM_BDTR_MOE};
TIM_HandleTypeDef htim4, htim15 = {.Instance=&timer15};
static uint32_t tick, turn_start, last_motion, turn_duration;
static float turn_error;
static unsigned turn_commands, frame_references;
static float forward, left, travel;
static RoutePosition position;
static HmiButton button;
static char request[32];
uint32_t HAL_GetTick(void) { return tick; }
static void HAL_UART_Transmit(int *handle, uint8_t *data, uint16_t size, uint32_t timeout)
{
    assert(handle == &huart4 && timeout == 4 && size < sizeof(request));
    memcpy(request, data, size);
    request[size] = 0;
}
bool Hmi_IsOnline(void) { return true; }
HmiButton Hmi_TakeButton(void) { HmiButton b = button; button = HMI_BUTTON_NONE; return b; }
bool Imu_GetGyro(ImuGyroSample *s) { *s = (ImuGyroSample){.timestamp_ms=tick}; return true; }
bool Tracking_GetDigital(TrackingDigitalSample *s) { (void)s; assert(0); return false; }
void Motor_Stop(void) { forward = left = 0; }
bool Motor_IsActive(void) { return forward || left; }
bool LineFollow_WheelsStill(uint32_t ms) { return !Motor_IsActive() && tick-last_motion >= ms; }
float LineFollow_PlanarMm(void) { return travel; }
RoutePosition LineFollow_Position(void) { return position; }
bool LineFollow_DriveMap(float f, float l, uint32_t ms)
{
    assert(ms == 10 && !AutoPick_AligningFrame());
    forward = f;
    left = l;
    return true;
}
bool LineFollow_DriveRecovery(float f, float l, uint32_t ms)
{
    assert(route.state == FIND_ROUTE || route.state == REPEAT_RETURN);
    return LineFollow_DriveMap(f, l, ms);
}
bool LineFollow_DriveFrame(float f, float l, uint32_t ms)
{
    assert(ms == 10 && ArmServo_AtHome() && AutoPick_AligningFrame() && frame_references==1);
    forward = f;
    left = l;
    return true;
}
bool LineFollow_DriveFifthPick(float f, float l, uint32_t ms)
{
    assert(ms == 10 && pick_mode == K230_PICK_FIFTH && ArmServo_AtPose(4,155,105,0));
    forward = f;
    left = l;
    return true;
}
void LineFollow_Update(const ImuGyroSample *s, float *bias, uint32_t ms)
{
    (void)s; (void)bias;
    if (Motor_IsActive()) last_motion = tick;
    position.forward += forward * ms / 1000;
    position.left += left * ms / 1000;
    travel += (fabsf(forward)+fabsf(left)) * ms / 1000;
}
void LineFollow_BeginRelativeTurn(float angle)
{
    if (angle == 0) {
        assert(turn_start && tick-turn_start>=turn_duration && ArmServo_AtHome());
        assert(!Motor_IsActive() && AutoPick_Completed() && !frame_references);
        ++frame_references;
        return;
    }
    assert(angle == 90 && AutoPick_Placing() && pick_mode == K230_DROP_SCAN);
    turn_start = tick;
}
float LineFollow_HeadingErrorDeg(void)
{
    return turn_start && tick-turn_start < turn_duration ? -90 : turn_error;
}
bool LineFollow_TurnInPlace(uint32_t ms) { assert(ms == 10); ++turn_commands; return true; }
void LineFollow_Reset(void) {}
void LineFollow_PrepareRestart(void) {}
float LineFollow_DistanceMm(void) { return 0; }
float LineFollow_YawDeg(void) { return 0; }
float LineFollow_ForwardMm(void) { return 0; }
float LineFollow_ForwardSpeedMmS(void) { return 0; }
LineReading LineFollow_Decode(uint8_t mask) { (void)mask; return (LineReading){0}; }
bool LineFollow_CenterOnLine(float l,uint32_t ms) { (void)l; (void)ms; return false; }
bool LineFollow_DiagonalToLine(float l,uint32_t ms) { (void)l; (void)ms; return false; }
bool LineFollow_Drive(float f,float l,bool ok,uint32_t ms)
{ (void)f; (void)l; (void)ok; (void)ms; return false; }
bool LineFollow_DriveLimited(float f,float l,bool ok,uint32_t ms,float cap)
{ (void)cap; return LineFollow_Drive(f,l,ok,ms); }

static void advance(unsigned ms)
{
    for (unsigned i = 0; i < ms; i += 10) {
        tick += 10;
        ArmServo_Process();
        K230_Process();
        StationRoute_Process();
    }
}
static void send_report(const char *tag, const char *payload)
{
    int n = snprintf(line, sizeof(line), "%s,%s", tag, payload);
    assert(n > 0 && (size_t)n + 3 < sizeof(line));
    uint8_t crc = 0;
    for (int i = 0; i < n; i++) {
        crc ^= line[i];
        for (int b = 0; b < 8; ++b) crc = (uint8_t)((crc << 1) ^ (crc & 128 ? 7 : 0));
    }
    snprintf(line+n, sizeof(line)-n, "*%02X", crc);
    length = (unsigned)n + 3;
    publish_line();
    advance(10);
}
static void report(const char *payload) { send_report(capture_tag, payload); }

/* 从路线实际选站入口取姿态，模拟五帧对中，逐步核对五站放块和回位。 */
static void check_block_poses(void)
{
    const uint8_t expected[][5] = {
        /* 抬升 A/B/C，框上 A，松爪后转回 A */
        {179,71,29,102,4}, {4,71,29,80,179}, {179,90,51,101,4},
        {4,90,51,82,4}, {4,90,51,82,179}
    };
    /* 下探、夹紧、抬升、转框、松爪、转回、回位。单位 ms，不含 PWM 装载。 */
    const uint16_t motion_ms[][7] = {
        {100,680,1180,560,680,700,1120}, {100,680,1180,580,680,700,1120},
        {100,680,1000,580,680,680,940},  {100,680,1000,580,680,580,940},
        {100,680,1000,580,680,680,940}
    };
    ArmServo_Home();
    for (unsigned n=0; n<1500 && !ArmServo_AtHome(); ++n) advance(10);
    assert(ArmServo_AtHome());
    for (unsigned i=0; i<5; ++i) {
        const uint8_t *p=expected[i];
        const uint8_t path[][4] = {
            {p[0],160,110,0}, {p[0],160,110,54}, {p[0],p[1],p[2],54},
            {p[3],p[1],p[2],54}, {p[3],p[1],p[2],0},
            {p[4],p[1],p[2],0}, {p[4],155,105,0}
        };
        route.stations_seen=i+1;
        if (i<4) {
            begin_station_detour(tick);
            route.state=WAIT_PICK_POSE;
            process_detour(tick,0,true,10);
            assert(route.state==STATION_PICK && pick_mode==K230_PICK_STANDARD);
        } else {
            start_fifth_pick();
            assert(pick_mode==K230_PICK_FIFTH);
        }
        /* 使用原地抓放单测循环，只推进这一块，避免触发底盘回线和下一阶段。 */
        route.state=RIGHT_PICK;
        route.tick_ms=tick;
        for (unsigned n=1; n<=5; ++n) {
            char msg[32];
            snprintf(msg,sizeof(msg),"P1,%u,0,0,0,1",n);
            report(msg);
        }
        unsigned step=0;
        uint32_t started=tick;
        bool saw_hold=false;
        for (unsigned n=0; n<1500 && AutoPick_Active(); ++n) {
            uint8_t goal[4];
            assert(ArmServo_GetTarget(goal));
            if (step<7 && !memcmp(goal,path[step],4)) {
                ++step;
                started=tick;
            }
            assert(step && !memcmp(goal,path[step-1],4));
            assert(ArmServo_AtTarget() == (tick-started >= motion_ms[i][step-1]+20U));
            if (step>=2 && step<=4 && ArmServo_AtTarget())
                assert(htim15.pulse[TIM_CHANNEL_2]==1100);
            if (step==4 && ArmServo_AtTarget()) {
                char status[24];
                snprintf(status,sizeof(status),"BIN HOLD %u",(unsigned)p[3]);
                assert(!strcmp(AutoPick_Status(),status));
                saw_hold=true;
            }
            advance(10);
        }
        assert(saw_hold && step==7 && AutoPick_Completed());
        assert(ArmServo_AtGripPose(p[4],155,105,0));
    }
    puts("PASS: 5 stations x 7 block poses and durations, bin angles, release and return");
}

static void check_turn_tolerance(void)
{
    const RouteState states[] = {FIFTH_TURN, FIFTH_TURN_LEFT, WAIT_FIFTH_ARM};
    for (unsigned i = 0; i < sizeof(states)/sizeof(states[0]); ++i) {
        for (int sign = -1; sign <= 1; sign += 2) {
            route.state = states[i];
            route.segment_ms = route.settle_ms = tick;
            turn_commands = 0;
            turn_error = sign * 2.0f;
            turn_at_fifth(tick, 10, 0);
            assert(!turn_commands && route.state == states[i]);
            turn_error = sign * 2.01f;
            turn_at_fifth(tick, 10, 0);
            assert(turn_commands == 1);
            assert(route.state == (states[i] == FIFTH_TURN_LEFT ? FIFTH_TURN_LEFT : FIFTH_TURN));
        }
    }
    turn_error = 0;
    route.state = IDLE;
}
/* 在原保持时间中途破坏夹爪输出。恢复后必须重新连续满足原保持时间。 */
static void interrupt_grip(uint8_t grip, unsigned hold_ms)
{
    uint8_t before[4], after[4];
    assert(ArmServo_GetTarget(before) && before[3]==grip && ArmServo_AtTarget());
    uint32_t *pulse=&htim15.pulse[TIM_CHANNEL_2];
    uint32_t expected=500U + grip*2000U/180U;
    assert(*pulse==expected);
    advance(100);
    *pulse=grip ? 500 : 1100;
    advance(hold_ms+10);
    assert(ArmServo_GetTarget(after) && !memcmp(before,after,sizeof(before)) && AutoPick_Active());
    *pulse=expected;
    advance(hold_ms);
    assert(ArmServo_GetTarget(after) && !memcmp(before,after,sizeof(before)) && AutoPick_Active());
}

static void start(unsigned turn_ms)
{
    Motor_Stop();
    turn_start = 0;
    frame_references = 0;
    turn_duration = turn_ms;
    ArmServo_Home2();
    for (unsigned n = 0; n < 2000 && !ArmServo_AtPose(4,155,105,0); ++n) {
        tick += 10;
        ArmServo_Process();
    }
    assert(ArmServo_AtPose(4,155,105,0));
    assert(htim4.pulse[TIM_CHANNEL_3]==544 && htim15.pulse[TIM_CHANNEL_2]==500);
    route.tick_ms = tick;
    route.target = STATION_FIFTH;
    route.stations_seen = 5;
    start_fifth_pick();
    assert(pick_mode == K230_PICK_FIFTH && capture_tag[0]);
    report("P1,11546,0,17,0,0");
    assert(forward == 40 && left == 0);
    report("P1,11547,0,0,-17,0");
    assert(!Motor_IsActive());
    advance(240);
    report("P1,11548,0,0,-17,0");
    assert(forward == 0 && left == 50);
    report("P1,11549,0,15,-13,1");
    assert(!Motor_IsActive());
    advance(240);
    report("P1,11550,0,15,-13,1");
    assert(AutoPick_StableFrames() == 1);
    report("O2,11553,0,L");
    assert(forward == 0 && left == -45 && !AutoPick_StableFrames());
    advance(130);
    assert(Motor_IsActive());
    advance(10);
    assert(!Motor_IsActive());
    advance(240);
    for (int i=1; i<=5; i++) {
        char msg[32];
        snprintf(msg, sizeof(msg), "P1,%d,0,0,0,1", i);
        report(msg);
        advance(130);
    }
    assert(pick_mode == K230_DROP_SCAN && !turn_start);
    bool saw_parallel = false;
    bool checked_close = false, checked_open = false;
    for (int i=0; i<1600 && route.state!=PLACE_FRAME; ++i) {
        advance(10);
        if (!checked_close && ArmServo_AtPose(4,160,110,54)) {
            interrupt_grip(54,350);
            assert(!turn_start && !AutoPick_Placing());
            checked_close = true;
        }
        if (!checked_open && ArmServo_AtPose(82,90,51,0)) {
            interrupt_grip(0,300);
            checked_open = true;
        }
        if (route.state == FIFTH_TURN_LEFT && AutoPick_Placing()) saw_parallel = true;
        if (!ArmServo_AtHome() || LineFollow_HeadingErrorDeg()) assert(pick_mode != K230_DROP_ALIGN);
    }
    assert(checked_close && checked_open && saw_parallel && route.state == PLACE_FRAME && StationRoute_Active());
    assert(ArmServo_AtHome() && !Motor_IsActive() && tick-turn_start >= turn_ms && frame_references==1);
    advance(240);
    assert(AutoPick_AligningFrame() && !strncmp(request,"V6\nT",4));
}
static void check_drive(const char *msg, int f, int l)
{
    report(msg);
    assert((forward>0)-(forward<0)==f && (left>0)-(left<0)==l);
    assert(!AutoPick_StableFrames());
    char old[10];
    strcpy(old,capture_tag);
    report("D4,50,B,320,78");
    assert(!Motor_IsActive() && AutoPick_StableFrames()==0);
    advance(240);
    assert(strcmp(old,capture_tag));
    send_report(old,"D4,51,B,320,78");
    assert(!Motor_IsActive() && AutoPick_StableFrames()==0);
}
static void lock_frame(void)
{
    const char *rows[] = {"D4,65534,B,310,76","D4,65535,B,330,80","D4,0,B,320,78"};
    for (unsigned i=0; i<3; i++) {
        report(rows[i]);
        advance(i == 0 ? 270 : 130);
        assert(AutoPick_StableFrames()==i+1);
        assert(AutoPick_AligningFrame()==(i!=2));
        assert(!Motor_IsActive());
    }
    assert(pick_mode == K230_PICK_OFF);
    assert(!strcmp(request,"V0\nSFRAME LOCKED\n"));
}
int main(void)
{
    assert(ArmServo_Init());
    uint8_t legacy[4]={180,155,105,0}, restored[4];
    int8_t trim;
    for (int a=0; a<=4; ++a) {
        legacy[0]=a;
        ArmServo_RestoreReference(legacy,0);
        assert(ArmServo_GetReference(restored,&trim) && restored[0]==4 && restored[3]==0);
    }
    legacy[0]=180;
    ArmServo_RestoreReference(legacy,0);
    assert(ArmServo_GetReference(restored,&trim) && restored[0]==179);
    ArmServo_Home();
    for (int n=0;n<1000 && !ArmServo_AtHome();n++) { tick+=10; ArmServo_Process(); }
    assert(ArmServo_AtGripPose(179,155,105,0) && htim4.pulse[TIM_CHANNEL_3]==2488);
    timer15.CCER=0;
    assert(!ArmServo_AtGripPose(179,155,105,0));
    timer15.CCER=TIM_CCER_CC2E;
    timer15.BDTR=0;
    assert(!ArmServo_AtGripPose(179,155,105,0));
    timer15.BDTR=TIM_BDTR_MOE;
    timer15.CR1=0;
    assert(!ArmServo_AtGripPose(179,155,105,0));
    timer15.CR1=TIM_CR1_CEN;
    assert(ArmServo_SetPose(180,155,105,0,12));
    for (int n=0;n<20;n++) { tick+=10; ArmServo_Process(); }
    assert(ArmServo_GetTarget(restored) && restored[0]==179 && htim4.pulse[TIM_CHANNEL_3]==2488);
    assert(!ArmServo_SetPose(181,155,105,0,0));
    assert(ArmServo_SetPose(0,155,105,0,-12));
    for (int n=0;n<200 && !ArmServo_AtTarget();n++) {
        tick+=10;
        ArmServo_Process();
        assert(htim4.pulse[TIM_CHANNEL_3]>=544 && htim4.pulse[TIM_CHANNEL_3]<=2488);
    }
    assert(ArmServo_AtTarget() && ArmServo_GetTarget(restored) && restored[0]==4);
    assert(htim4.pulse[TIM_CHANNEL_3]==544 && htim15.pulse[TIM_CHANNEL_2]==500);
    check_block_poses();
    check_turn_tolerance();
    start(800);
    check_drive("D4,1,F,312,100",0,-1);
    check_drive("D4,2,B,324,84",0,-1);
    check_drive("D4,3,B,312,66",0,1);
    check_drive("D4,4,T,320,78",0,-1);
    check_drive("D4,5,B,173,78",1,0);
    check_drive("D4,6,B,331,78",-1,0);
    check_drive("D4,6,B,309,78",1,0);
    check_drive("D4,6,T,310,96",0,-1);
    check_drive("D4,7,L,530,20",1,0);
    check_drive("D4,8,R,100,30",-1,0);
    check_drive("D4,9,S,100,15",0,1);
    check_drive("D4,10,B,320,75",0,1);
    check_drive("D4,11,B,320,81",0,-1);
    report("D4,12,B,320,81");
    advance(80);
    assert(!Motor_IsActive() && AutoPick_StableFrames()==0);
    advance(240);
    report("D4,1,B,320,78");
    report("D4,1,B,320,78");
    report("D4,4,B,320,78");
    assert(AutoPick_StableFrames()==1);
    strcpy(line,"D4,2,B,320,78*00");
    length = (unsigned)strlen(line);
    publish_line();
    advance(10);
    assert(!AutoPick_StableFrames());
    report("D2,5,L,C,78");
    report("D4,6,B,640,78");
    report("D4,7,S,320,78");
    report("D4,8,B,320,100");
    assert(!AutoPick_StableFrames() && !Motor_IsActive());
    report("D4,9,F,320,100");
    advance(200);
    assert(Motor_IsActive());
    advance(130);
    assert(!Motor_IsActive());
    advance(230);
    lock_frame();
    const uint8_t goal[][4] = {{179,78,45,0},{92,78,45,0},{92,90,36,0},{92,90,36,80},
                                {92,70,36,80},{179,70,36,80},{179,135,86,80},{179,135,86,0}};
    unsigned step=0;
    bool checked_grip=false, checked_release=false;
    uint32_t turn_started = 0, empty_ms = 0, loaded_ms = 0;
    for (int i=0;i<1500 && StationRoute_Active();i++) {
        uint8_t pose[4];
        assert(ArmServo_GetTarget(pose) && !Motor_IsActive());
        if (step<8 && !memcmp(pose,goal[step],4)) {
            step++;
            if (step==2 || step==6) turn_started=tick;
        }
        assert(step && !memcmp(pose,goal[step-1],4));
        if (step==4 && !checked_grip && ArmServo_AtTarget()) {
            interrupt_grip(80,500);
            checked_grip=true;
        }
        if (step==8 && !checked_release && ArmServo_AtTarget()) {
            interrupt_grip(0,350);
            checked_release=true;
        }
        if (step==2 && !empty_ms && ArmServo_AtTarget()) empty_ms=tick-turn_started;
        if (step==6 && !loaded_ms && ArmServo_AtTarget()) loaded_ms=tick-turn_started;
        advance(10);
    }
    assert(checked_grip && checked_release && empty_ms==640 && loaded_ms==940);
    assert(step==8 && route.state==AT_TARGET && ArmServo_AtGripPose(179,135,86,0));
    assert(!StationRoute_Active() && !strcmp(StationRoute_Status(),"FRAME PLACED"));
    assert(!strcmp(request,"V0\nSFRAME PLACED\n"));
    start(8500);
    lock_frame();
    /* 在带框转回 179° 途中停车，按动作触发，不依赖前面各步的总时长。 */
    uint8_t held[4];
    for (unsigned i=0; i<1000; ++i) {
        assert(ArmServo_GetTarget(held));
        if (!memcmp(held, goal[5], sizeof(held))) break;
        advance(10);
    }
    assert(!memcmp(held, goal[5], sizeof(held)));
    advance(200);
    assert(!ArmServo_AtTarget());
    button = HMI_BUTTON_2;
    advance(10);
    assert(!StationRoute_Active() && route.state==STOP_KEY && !Motor_IsActive());
    assert(!strcmp(request,"V0\nSSTOP KEY\n"));
    assert(ArmServo_GetTarget(held) && held[0]>92 && held[0]<179);
    assert(held[1]==70 && held[2]==36 && held[3]==80);
    /* 中途指令可以是小数角，直接核对四路 PWM 是否持续保持。 */
    TIM_HandleTypeDef held4 = htim4, held15 = htim15;
    for (unsigned i=0; i<300; ++i) {
        advance(10);
        assert(ArmServo_AtTarget());
        assert(!memcmp(&held4, &htim4, sizeof(held4)));
        assert(!memcmp(&held15, &htim15, sizeof(held15)));
    }
    start(1000);
    lock_frame();
    position.left += 0.2f;
    advance(20);
    assert(StationRoute_Active());
    position.left += 4;
    advance(20);
    assert(route.state==PICK_FAILED && !strcmp(StationRoute_Status(),"FRAME MOVED"));
    assert(!strcmp(request,"V0\nSFRAME MOVED\n"));
    start(1000);
    travel += 301;
    advance(10);
    assert(AutoPick_AligningFrame());
    travel += 299;
    advance(10);
    assert(!StationRoute_Active() && !strcmp(StationRoute_Status(),"FRAME LIMIT"));
    assert(!strcmp(request,"V0\nSFRAME LIMIT\n"));
    start(1000);
    advance(26000);
    assert(AutoPick_AligningFrame());
    advance(24000);
    assert(!StationRoute_Active() && !Motor_IsActive() && route.state==PICK_FAILED);
    assert(!strcmp(StationRoute_Status(),"FRAME TIMEOUT") && ArmServo_AtHome());
    assert(!strcmp(request,"V0\nSFRAME TIMEOUT\n"));
    puts("PASS: fifth pickup + both turn timings, D4 alignment, freshness, 8 poses, stop and timeout");
}
