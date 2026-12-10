/* Native test: gcc -std=c11 -Wall -Wextra -Werror -Itools/tests/hmi
 * -IApp -ICore/Inc tools/tests/hmi/test_hmi.c -o output/hmi-small/test_hmi.exe */
#include <assert.h>
#include "../../../App/hmi.c"

static bool sample_ready;
bool Imu_GetGyro(ImuGyroSample *sample)
{
    *sample = (ImuGyroSample){.raw = {-32768, 32767, -1}, .sequence = 2147483647};
    return sample_ready;
}
const char *StationRoute_Status(void) { return "DRIVE FAULT"; }

static void response(uint32_t value)
{
    receive_byte(0x71);
    for (unsigned i = 0; i < 4; ++i) {
        receive_byte((uint8_t)value);
        value >>= 8;
    }
    for (unsigned i = 0; i < 3; ++i) receive_byte(0xff);
}
static void touch(unsigned id, unsigned event)
{
    const uint8_t frame[] = {0x65, 0, id, event, 0xff, 0xff, 0xff};
    for (unsigned i = 0; i < sizeof(frame); ++i) receive_byte(frame[i]);
}

static void validate_draws(unsigned width, unsigned height)
{
    unsigned offset = 0, drawings = 0;
    while (offset < hmi.tx_length) {
        char command[100];
        unsigned length = 0;
        while (offset < hmi.tx_length && hmi.tx[offset] != 0xff) {
            assert(length + 1 < sizeof(command));
            command[length++] = (char)hmi.tx[offset++];
        }
        command[length] = 0;
        assert(offset + 3 <= hmi.tx_length);
        assert(hmi.tx[offset] == 0xff && hmi.tx[offset+1] == 0xff && hmi.tx[offset+2] == 0xff);
        offset += 3;
        unsigned x, y, w, h;
        if (sscanf(command, "xstr %u,%u,%u,%u", &x, &y, &w, &h) == 4) {
            assert(x + w <= width && y + h <= height);
            ++drawings;
        }
        if (drawings == 1) assert(strstr(command, "\"-500.00\""));
        if (drawings == 2) assert(strstr(command, "\"+499.98\""));
        if (drawings == 3) assert(strstr(command, "\"-0.02\""));
    }
    assert(drawings == 5);
}

static void exercise(uint32_t project, unsigned width, unsigned height, const char *fixture)
{
    memset(&hmi, 0, sizeof(hmi));
    memset((void *)&hmi_diag, 0, sizeof(hmi_diag));
    tick = 0;
    sample_ready = true;
    assert(Hmi_Init());
    Hmi_Process();
    assert(hmi.expected == REPLY_PROJECT);
    response(42);
    touch(1, 0);
    assert(!Hmi_IsOnline() && Hmi_TakeButton() == HMI_BUTTON_NONE);
    response(project);
    assert(Hmi_IsOnline() && hmi_diag.project_id == project);
    hmi.tx_index = hmi.tx_length;
    Hmi_Process();
    assert(hmi.expected == REPLY_SEQUENCE && hmi.expected_sequence == 0 && !hmi.label_pending);
    unsigned label_x = width == 240 ? 163 : 359;
    unsigned label_y = width == 240 ? 278 : 226;
    unsigned strokes = 0;
    for (size_t i = 0; i < hmi.tx_length;) {
        char command[64];
        size_t n = 0;
        while (i < hmi.tx_length && hmi.tx[i] != 0xff) {
            assert(n + 1 < sizeof(command));
            command[n++] = (char)hmi.tx[i++];
        }
        command[n] = 0;
        assert(i + 3 <= hmi.tx_length && !memcmp(hmi.tx + i, "\xff\xff\xff", 3));
        i += 3;
        unsigned x, y, x2, y2;
        if (!strncmp(command, "fill ", 5)) {
            assert(sscanf(command, "fill %u,%u,%u,%u", &x, &y, &x2, &y2) == 4);
            assert(x == label_x && y == label_y && x2 == 66 && y2 == 26);
        } else if (sscanf(command, "line %u,%u,%u,%u", &x, &y, &x2, &y2) == 4) {
            assert(x >= label_x && x < label_x + 66 && x2 >= label_x && x2 < label_x + 66);
            assert(y >= label_y && y < label_y + 26 && y2 >= label_y && y2 < label_y + 26);
            ++strokes;
        }
    }
    assert(strokes == 31);
    response(0);
    hmi.tx_index = hmi.tx_length;
    tick += 100;
    Hmi_Process();
    assert(hmi.expected == REPLY_SEQUENCE && hmi.expected_sequence == 2147483647);
    assert(hmi.tx_length <= sizeof(hmi.tx));
    validate_draws(width, height);
    FILE *file = fopen(fixture, "wb");
    assert(file);
    assert(fwrite(hmi.tx, 1, hmi.tx_length, file) == hmi.tx_length);
    fclose(file);
    response(0xff00ffffU);
    assert(hmi.expected == REPLY_SEQUENCE && hmi_diag.update_acks == 1);
    response(2147483647);
    assert(hmi_diag.update_acks == 2);
    touch(1, 1);
    assert(Hmi_TakeButton() == HMI_BUTTON_NONE);
    for (unsigned id = 1; id <= 3; ++id) touch(id, 0);
    for (unsigned id = 1; id <= 3; ++id) assert(Hmi_TakeButton() == (HmiButton)id);
    sample_ready = false;
    tick += 100;
    hmi.tx_index = hmi.tx_length;
    Hmi_Process();
    assert(hmi.expected_sequence == 0);
    touch(1, 0);
    tick += 250;
    Hmi_Process();
    assert(!Hmi_IsOnline() && hmi_diag.reply_timeouts == 1);
    assert(Hmi_TakeButton() == HMI_BUTTON_NONE);
    tick += 250;
    Hmi_Process();
    response(project == HMI_PROJECT_ID ? HMI_SMALL_PROJECT_ID : HMI_PROJECT_ID);
    assert(Hmi_IsOnline() && hmi.label_pending);
    const uint8_t reset[] = {0x88, 0xff, 0xff, 0xff};
    for (unsigned i = 0; i < sizeof(reset); ++i) receive_byte(reset[i]);
    assert(!Hmi_IsOnline());
}

int main(void)
{
    exercise(HMI_PROJECT_ID, 480, 272, "output/hmi-small/fixture_large.bin");
    exercise(HMI_SMALL_PROJECT_ID, 240, 320, "output/hmi-small/fixture_small.bin");
    puts("PASS: both layouts, bounds, gyro extrema, 10-digit sequence, ACK, buttons, timeout, reconnect and reset");
}
