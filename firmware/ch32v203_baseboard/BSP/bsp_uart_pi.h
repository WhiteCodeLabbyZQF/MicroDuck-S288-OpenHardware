/**
 * @file    bsp_uart_pi.h
 * @brief   树莓派 USART2 (921600 bps) 循环 DMA 接收与 IDLE 中断驱动接口
 * @author  white
 * @date    2026-12-28
 * @version v1.0.0
 */
#ifndef __BSP_UART_PI_H
#define __BSP_UART_PI_H

#include <stdint.h>
#include <stdbool.h>

#ifdef __cplusplus
extern "C" {
#endif

/** 初始化 USART2 引脚、DMA1_Ch6 循环缓冲与 IDLE 中断。 */
void     bsp_pi_init(void);

/** 时钟恢复后重配 USART2 921600 bps 波特率与使能位。 */
void     bsp_pi_reinit_baud(void);

/** 阻塞发送 len 字节数据至树莓派。 */
void     bsp_pi_tx(const uint8_t *data, uint16_t len);

/** 返回 DMA 环形接收缓冲中当前未读字节数。 */
uint16_t bsp_pi_available(void);

/** 非阻塞读取最多 max_len 字节至 buf，返回实际读出字节数。 */
uint16_t bsp_pi_read(uint8_t *buf, uint16_t max_len);

/** 查询/清除/置位 USART2 IDLE 帧尾空闲事件标志。 */
bool     bsp_pi_idle_flag(void);
void     bsp_pi_clear_idle(void);
void     bsp_pi_notify_idle(void);

#ifdef __cplusplus
}
#endif

#endif /* __BSP_UART_PI_H */
