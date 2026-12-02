#ifndef IMU_H
#define IMU_H

#include <stdbool.h>
#include <stdint.h>

typedef enum {
    IMU_WAITING = 0,
    IMU_OK,
    IMU_SPI_ERROR,
    IMU_BAD_ID,
    IMU_SELF_TEST_FAILED,
    IMU_CONFIG_ERROR,
    IMU_DATA_TIMEOUT
} ImuStatus;

typedef struct {
    uint32_t sequence;
    uint32_t timestamp_ms;
    int16_t raw[3];
    float dps[3];
} ImuGyroSample;

/* 在 GPIO 和 SPI4 初始化后，启动 BMI088 陀螺仪并检查器件 ID、内建自检和配置。 */
bool Imu_Init(void);
/* 在主循环中调用，收到 INT3 新数据通知后一次读取三个轴。 */
void Imu_Process(void);
/* 在 PD4 的 EXTI 回调中调用。 */
void Imu_DataReadyIRQ(void);
/* 从主循环读取最近一次有效样本。顺序为传感器的 X、Y、Z，dps 单位为度/秒。
 * 未收到有效样本或数据超时时返回 false。角速度保留传感器自身零偏。 */
bool Imu_GetGyro(ImuGyroSample *sample);

#endif
