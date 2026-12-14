/* gcc -std=c11 -Wall -Wextra -Werror -Itools/tests/placement -IApp tools/tests/placement/test_placement.c App/auto_pick.c App/arm_servo.c -lm -o build/tests/placement.exe */
#include <assert.h>
#include <string.h>
#include "../../../App/k230.c"
#include "../../../App/station_route.c"

static uint32_t tick, turn_start, last_motion, turn_duration;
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
    assert(ms == 10 && ArmServo_AtHome());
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
    assert(angle == 90 && AutoPick_Placing() && pick_mode == K230_DROP_SCAN);
    turn_start = tick;
}
float LineFollow_HeadingErrorDeg(void)
{
    return turn_start && tick-turn_start < turn_duration ? -90 : 0;
}
bool LineFollow_TurnInPlace(uint32_t ms) { assert(ms == 10); return true; }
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
static void start(unsigned turn_ms)
{
    Motor_Stop();
    turn_start = 0;
    turn_duration = turn_ms;
    ArmServo_Home2();
    for (unsigned n = 0; n < 2000 && !ArmServo_AtPose(0,155,105,0); ++n) {
        tick += 10;
        ArmServo_Process();
    }
    assert(ArmServo_AtPose(0,155,105,0));
    route.tick_ms = tick;
    route.target = STATION_FIFTH;
    route.stations_seen = 5;
    start_fifth_pick();
    assert(pick_mode == K230_PICK_FIFTH && capture_tag[0]);
    for (int i=1; i<=5; i++) {
        char msg[32];
        snprintf(msg, sizeof(msg), "P1,%d,0,0,0,1", i);
        report(msg);
        advance(130);
    }
    assert(pick_mode == K230_DROP_SCAN && !turn_start);
    bool saw_parallel = false;
    for (int i=0; i<1600 && route.state!=PLACE_FRAME; ++i) {
        advance(10);
        if (route.state == FIFTH_TURN_LEFT && AutoPick_Placing()) saw_parallel = true;
        if (!ArmServo_AtHome() || LineFollow_HeadingErrorDeg()) assert(pick_mode != K230_DROP_ALIGN);
    }
    assert(saw_parallel && route.state == PLACE_FRAME && StationRoute_Active());
    assert(ArmServo_AtHome() && !Motor_IsActive() && tick-turn_start >= turn_ms);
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
    const uint8_t goal[][4] = {{180,78,45,0},{92,78,45,0},{92,90,36,0},{92,90,36,80},
                                {92,70,36,80},{180,70,36,80},{180,135,86,80},{180,135,86,0}};
    unsigned step=0;
    for (int i=0;i<1500 && StationRoute_Active();i++) {
        uint8_t pose[4];
        assert(ArmServo_GetTarget(pose) && !Motor_IsActive());
        if (step<8 && !memcmp(pose,goal[step],4)) step++;
        assert(step && !memcmp(pose,goal[step-1],4));
        advance(10);
    }
    assert(step==8 && route.state==AT_TARGET && ArmServo_AtPose(180,135,86,0));
    assert(!StationRoute_Active() && !strcmp(StationRoute_Status(),"FRAME PLACED"));
    assert(!strcmp(request,"V0\nSFRAME PLACED\n"));
    start(8500);
    lock_frame();
    advance(5500);
    button = HMI_BUTTON_2;
    advance(10);
    assert(!StationRoute_Active() && route.state==STOP_KEY && !Motor_IsActive());
    assert(!strcmp(request,"V0\nSSTOP KEY\n"));
    uint8_t held[4];
    assert(ArmServo_GetTarget(held) && held[3]==80);
    advance(3000);
    assert(ArmServo_AtPose(held[0],held[1],held[2],held[3]));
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
