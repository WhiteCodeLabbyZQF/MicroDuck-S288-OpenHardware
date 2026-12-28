/**
 * @file    board_config.h
 * @brief   MicroDuck V1 底板硬件引脚映射、144 MHz 系统时钟与协议/安全超时常量配置
 * @author  white
 * @date    2026-12-28
 * @version v1.0.0
 */
#ifndef __BOARD_CONFIG_H
#define __BOARD_CONFIG_H

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/* ------------------------------------------------------------------------- */
/* 固件版本与系统时钟                                                         */
/* ------------------------------------------------------------------------- */
#define FW_VERSION_MAJOR         (2u)
#define FW_VERSION_MINOR         (0u)
#define FW_VERSION_U16           ((uint16_t)((FW_VERSION_MAJOR << 8) | FW_VERSION_MINOR))

#define BOARD_SYSCLK_HZ          (144000000UL)   /* 8 MHz 外部晶振 HSE x 18 = 144 MHz */

/* ------------------------------------------------------------------------- */
/* 舵机总线 (USART1, 单线半双工, 经 U6 SN74LVC1T45 3.3V <-> 5V 电平转换)      */
/* ------------------------------------------------------------------------- */
#define SERVO_USART              USART1
#define SERVO_BAUD               (4000000UL)     /* 4.000 Mbps 8N1 (144 MHz / 36 精确整除) */
#define SERVO_GPIO               GPIOA
#define SERVO_PIN_DATA           GPIO_Pin_9      /* PA9  : 单线半双工收发共用数据线 */
#define SERVO_PIN_DIR            GPIO_Pin_10     /* PA10 : U6 方向脚 (1=A->B发送, 0=B->A接收) */

#define SERVO_MAX_COUNT          (15u)           /* 支持 ID 0..14 共 15 颗舵机 (ID 15 广播禁用) */
#define SERVO_RX_TIMEOUT_US      (600u)          /* 单颗舵机接收总超时 (正常回包约 240 us) */
#define SERVO_RX_SILENCE_US      (25u)           /* 收满 >=25B 后帧尾静默早停时间，加速批量轮询 */
#define SERVO_SWD_TIMEOUT_US     (3000u)         /* SWD 离线调试单颗探测超时 */

/* ------------------------------------------------------------------------- */
/* 树莓派通信串口 (USART2, 全双工 + DMA1_Ch6 循环接收 + IDLE 空闲中断)         */
/* ------------------------------------------------------------------------- */
#define PI_USART                 USART2
#define PI_BAUD                  (921600UL)      /* 921600 bps, 8N1，对接 Pi /dev/ttyAMA0 */
#define PI_GPIO                  GPIOA
#define PI_PIN_TX                GPIO_Pin_2      /* PA2 -> Pi GPIO15 (RXD) */
#define PI_PIN_RX                GPIO_Pin_3      /* PA3 <- Pi GPIO14 (TXD) */
#define PI_DMA                   DMA1_Channel6   /* USART2_RX 硬件 DMA 通道 */
#define PI_RX_BUF_SIZE           (1024u)         /* 必须为 2 的幂次，便于掩码回卷运算 */

/* ------------------------------------------------------------------------- */
/* 板载 6 轴 IMU (ICM-42670-P, SPI1 主机 4.5 MHz + PA4 软件片选)              */
/* ------------------------------------------------------------------------- */
#define IMU_SPI                  SPI1
#define IMU_SPI_GPIO             GPIOA
#define IMU_PIN_CS               GPIO_Pin_4      /* PA4  : 软件片选 (低电平有效) */
#define IMU_PIN_SCK              GPIO_Pin_5      /* PA5  : SPI1 时钟 */
#define IMU_PIN_MISO             GPIO_Pin_6      /* PA6  : SPI1 主入从出 */
#define IMU_PIN_MOSI             GPIO_Pin_7      /* PA7  : SPI1 主出从入 */

/* ------------------------------------------------------------------------- */
/* 周期调度与安全保护时间阈值 (单位: 微秒 us)                                 */
/* ------------------------------------------------------------------------- */
#define IMU_POLL_INTERVAL_US     (900u)          /* 后台 DRDY 轮询间隔 (IMU 输出率 200 Hz = 5 ms) */
#define IMU_RETRY_INTERVAL_US    (1000000u)      /* IMU 初始化失败或掉线时的重试间隔 (1 s) */
#define ARM_TIMEOUT_US           (500000u)       /* 解锁看门狗：500 ms 未收到有效同步帧自动上锁 */
#define BRIDGE_FRAME_TIMEOUT_US  (15000u)        /* 串口半截残帧超时作废阈值 (15 ms) */

#ifdef __cplusplus
}
#endif

#endif /* __BOARD_CONFIG_H */
