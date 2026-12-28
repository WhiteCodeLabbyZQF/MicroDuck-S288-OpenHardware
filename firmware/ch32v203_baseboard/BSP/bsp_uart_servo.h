/**
 * @file    bsp_uart_servo.h
 * @brief   宇树 S288 4 Mbps 单线半双工 UART1 板级驱动接口
 * @author  white
 * @date    2026-12-28
 * @version v1.0.0
 */
#ifndef __BSP_UART_SERVO_H
#define __BSP_UART_SERVO_H

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/** 初始化 PA9/PA10 引脚与 USART1 4 Mbps 半双工总线。 */
void     bsp_servo_init(void);

/** 时钟恢复后重配 USART1 4.000 Mbps 波特率。 */
void     bsp_servo_reinit_baud(void);

/** 发送舵机命令帧，等待 TC 完成后自动切回接收态。 */
void     bsp_servo_tx(const uint8_t *data, uint16_t len);

/**
 * @brief  在超时内接收舵机回包：滤除 0.7V 空闲引起的 FE/NE/ORE 毛刺，
 *         并在收满 >=25B 且静默 SERVO_RX_SILENCE_US 后提前返回。
 */
uint16_t bsp_servo_rx(uint8_t *buf, uint16_t max_len, uint32_t timeout_us);

/** 执行一次先发后收的半双工总线交换，返回接收到的有效字节数。 */
uint16_t bsp_servo_exchange(const uint8_t *tx, uint16_t tx_len,
                            uint8_t *rx, uint16_t rx_max, uint32_t timeout_us);

/** 获取最近一次接收的 USART1 状态寄存器并集与滤除错误计数（SWD 诊断用）。 */
uint16_t bsp_servo_last_status(void);
uint32_t bsp_servo_last_faults(void);

#ifdef __cplusplus
}
#endif

#endif /* __BSP_UART_SERVO_H */
