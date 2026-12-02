#include "imu.h"
#include "spi.h"
#include <string.h>

/* BMI088 陀螺仪寄存器。SPI 读命令的最高位置 1，地址后的第一字节就是读值。 */
enum {
    GYRO_REG_ID = 0x00,
    GYRO_REG_X_LSB = 0x02,
    GYRO_REG_RANGE = 0x0F,
    GYRO_REG_BANDWIDTH = 0x10,
    GYRO_REG_POWER = 0x11,
    GYRO_REG_RESET = 0x14,
    GYRO_REG_INT_ENABLE = 0x15,
    GYRO_REG_INT_IO = 0x16,
    GYRO_REG_INT_MAP = 0x18,
    GYRO_REG_SELF_TEST = 0x3C,
    GYRO_ID = 0x0F,
    GYRO_AXIS_BYTES = 6,
    GYRO_RESET_WAIT_MS = 31,
    GYRO_SAMPLE_TIMEOUT_MS = 25,
    SPI_TIMEOUT_MS = 2
};

/* VS Code 可以观察 imu 的 ID、自检、配置及实时角速度。 */
static volatile struct {
    ImuGyroSample sample;
    uint32_t spi_errors;
    uint32_t skipped_edges;
    ImuStatus status;
    uint8_t chip_id;
    uint8_t self_test;
    uint8_t config_reg;
    uint8_t config_value;
} imu;

static volatile uint32_t data_ready_edges;
static uint32_t processed_edges;
static uint32_t last_sample_ms;
static bool configured;

static bool transfer(uint8_t *tx, uint8_t *rx, uint16_t length)
{
    HAL_GPIO_WritePin(IMU_CS_G_GPIO_Port, IMU_CS_G_Pin, GPIO_PIN_RESET);
    HAL_StatusTypeDef result = HAL_SPI_TransmitReceive(&hspi4, tx, rx, length, SPI_TIMEOUT_MS);
    HAL_GPIO_WritePin(IMU_CS_G_GPIO_Port, IMU_CS_G_Pin, GPIO_PIN_SET);
    if (result != HAL_OK) {
        ++imu.spi_errors;
        imu.status = IMU_SPI_ERROR;
        return false;
    }
    return true;
}

static bool read_gyro(uint8_t reg, uint8_t *data, uint16_t length)
{
    uint8_t tx[GYRO_AXIS_BYTES + 1] = {reg | 0x80U};
    uint8_t rx[GYRO_AXIS_BYTES + 1];
    if (!transfer(tx, rx, length + 1U)) {
        return false;
    }
    memcpy(data, rx + 1, length);
    return true;
}

static bool write_gyro(uint8_t reg, uint8_t value)
{
    uint8_t tx[] = {reg, value};
    uint8_t rx[sizeof(tx)];
    return transfer(tx, rx, sizeof(tx));
}

static bool check_id(void)
{
    uint8_t id;
    if (!read_gyro(GYRO_REG_ID, &id, 1)) {
        return false;
    }
    imu.chip_id = id;
    if (id != GYRO_ID) {
        imu.status = IMU_BAD_ID;
        return false;
    }
    return true;
}

static bool reset_gyro(void)
{
    if (!write_gyro(GYRO_REG_RESET, 0xB6)) {
        return false;
    }
    HAL_Delay(GYRO_RESET_WAIT_MS);
    return check_id();
}

static bool self_test_gyro(void)
{
    enum { TRIGGER = 0x01, READY = 0x02, FAIL = 0x04, RATE_OK = 0x10 };
    if (!write_gyro(GYRO_REG_SELF_TEST, TRIGGER)) {
        return false;
    }
    for (unsigned i = 0; i < 100; ++i) {
        uint8_t result;
        HAL_Delay(1);
        if (!read_gyro(GYRO_REG_SELF_TEST, &result, 1)) {
            return false;
        }
        imu.self_test = result;
        if ((result & (READY | FAIL | RATE_OK)) == (READY | RATE_OK)) {
            /* 按 Bosch 的自检流程，复位陀螺仪后再写采样配置。 */
            return reset_gyro();
        }
        if ((result & (READY | FAIL)) == (READY | FAIL)) {
            break;
        }
    }
    imu.status = IMU_SELF_TEST_FAILED;
    return false;
}

bool Imu_Init(void)
{
    static const struct { uint8_t reg, value, mask; } settings[] = {
        {GYRO_REG_POWER,      0x00, 0xFF}, /* 正常模式 */
        {GYRO_REG_RANGE,      0x02, 0x07}, /* ±500 度/秒 */
        {GYRO_REG_BANDWIDTH,  0x04, 0x07}, /* 200 Hz，23 Hz 低通 */
        {GYRO_REG_INT_IO,     0x01, 0x03}, /* INT3 推挽，上升沿有效 */
        {GYRO_REG_INT_MAP,    0x01, 0x01}, /* 新数据事件映射到 INT3 */
        {GYRO_REG_INT_ENABLE, 0x80, 0xC0}  /* 开启新数据事件 */
    };
    configured = false;
    imu.status = IMU_WAITING;
    imu.sample.sequence = 0;
    /* 两个片选空闲时均拉高。PA4 保持高电平，隔离共用 SPI 总线上的加速度计。 */
    HAL_GPIO_WritePin(IMU_CS_A_GPIO_Port, IMU_CS_A_Pin, GPIO_PIN_SET);
    HAL_GPIO_WritePin(IMU_CS_G_GPIO_Port, IMU_CS_G_Pin, GPIO_PIN_SET);
    HAL_Delay(GYRO_RESET_WAIT_MS);
    if (!check_id() || !reset_gyro() || !self_test_gyro()) {
        return false;
    }
    for (unsigned i = 0; i < sizeof(settings) / sizeof(settings[0]); ++i) {
        imu.config_reg = settings[i].reg;
        if (!write_gyro(settings[i].reg, settings[i].value)) {
            return false;
        }
        /* 电源状态切换留足 30 ms，其余寄存器满足连续写的间隔要求。 */
        HAL_Delay(i == 0 ? GYRO_RESET_WAIT_MS : 1U);
        uint8_t actual;
        if (!read_gyro(settings[i].reg, &actual, 1)) {
            return false;
        }
        imu.config_value = actual;
        if ((actual & settings[i].mask) != settings[i].value) {
            imu.status = IMU_CONFIG_ERROR;
            return false;
        }
    }
    processed_edges = data_ready_edges;
    last_sample_ms = HAL_GetTick();
    configured = true;
    return true;
}

void Imu_DataReadyIRQ(void)
{
    /* 中断只记录事件，SPI 读数放在主循环中。 */
    ++data_ready_edges;
}

void Imu_Process(void)
{
    if (!configured) {
        return;
    }
    uint32_t now = HAL_GetTick();
    uint32_t edges = data_ready_edges;
    if (edges == processed_edges) {
        if (now - last_sample_ms >= GYRO_SAMPLE_TIMEOUT_MS) {
            imu.status = IMU_DATA_TIMEOUT;
        }
        return;
    }
    imu.skipped_edges += edges - processed_edges - 1U;
    processed_edges = edges;
    uint8_t data[GYRO_AXIS_BYTES];
    if (!read_gyro(GYRO_REG_X_LSB, data, sizeof(data))) {
        return;
    }
    for (unsigned axis = 0; axis < 3; ++axis) {
        uint32_t packed = data[2U * axis] | ((uint32_t)data[2U * axis + 1U] << 8);
        int16_t raw = (int16_t)((int32_t)packed - (packed >= 32768U ? 65536 : 0));
        imu.sample.raw[axis] = raw;
        imu.sample.dps[axis] = raw * (500.0f / 32768.0f);
    }
    imu.sample.timestamp_ms = now;
    ++imu.sample.sequence;
    last_sample_ms = now;
    imu.status = IMU_OK;
}

bool Imu_GetGyro(ImuGyroSample *sample)
{
    if (sample == NULL || imu.status != IMU_OK || HAL_GetTick() - last_sample_ms >= GYRO_SAMPLE_TIMEOUT_MS) {
        return false;
    }
    *sample = imu.sample;
    return true;
}
