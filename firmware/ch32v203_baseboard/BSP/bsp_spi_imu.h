/**
 * @file    bsp_spi_imu.h
 * @brief   SPI1 IMU 片选和收发板级支持包
 * @author  white
 * @date    2026-12-28
 * @version v1.0.0
 */
#ifndef __BSP_SPI_IMU_H
#define __BSP_SPI_IMU_H

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

void bsp_spi_imu_init(void);

/** 全双工传输 len 字节，期间片选拉低、结束后拉高。tx 可为 NULL（发送 0）。 */
void bsp_spi_imu_xfer(const uint8_t *tx, uint8_t *rx, uint16_t len);

uint8_t bsp_spi_imu_byte(uint8_t byte);   /* 单字节传输（不管理片选） */
void    bsp_spi_imu_cs(uint8_t level);    /* 0=选中 1=释放 */

#ifdef __cplusplus
}
#endif

#endif /* __BSP_SPI_IMU_H */
