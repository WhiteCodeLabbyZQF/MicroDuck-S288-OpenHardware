/**
 * @file    drv_icm42670p.h
 * @brief   ICM-42670-P SPI 寄存器和原始采样驱动
 * @author  white
 * @date    2026-12-28
 * @version v1.0.0
 */
#ifndef __DRV_ICM42670P_H
#define __DRV_ICM42670P_H

#include <stdint.h>
#include <stdbool.h>

#ifdef __cplusplus
extern "C" {
#endif

/** 原始定点采样值（16 位有符号） */
typedef struct {
    int32_t ax, ay, az;   /* 加速度原始值 */
    int32_t gx, gy, gz;   /* 角速度原始值 */
    int32_t temp;         /* 温度原始值 */
} imu_sample_t;

void drv_imu_init(void);
bool drv_imu_ready(void);                     /* WHO_AM_I + 配置自检是否通过 */
bool drv_imu_read(imu_sample_t *sample);      /* 有新数据时读一组，返回是否有新数据 */
uint8_t drv_imu_whoami(void);                 /* 读取的 WHO_AM_I 值 */

#ifdef __cplusplus
}
#endif

#endif /* __DRV_ICM42670P_H */
