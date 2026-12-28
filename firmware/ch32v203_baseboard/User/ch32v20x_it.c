/**
 * @file    ch32v20x_it.c
 * @brief   CH32V203 外设中断服务例程实现（USART2 树莓派串口 IDLE 空闲中断）
 * @author  white
 * @date    2026-12-28
 * @version v1.0.0
 */
#include "ch32v20x_it.h"
#include "bsp_uart_pi.h"
#include "ch32v20x.h"

/**
 * @brief  USART2 全局中断服务函数。
 *         当树莓派发完一帧串口数据且总线进入空闲态时触发 IDLE 中断；
 *         按 CH32V20x 手册要求依次读取 STATR 与 DATAR 清除 IDLE 标志，并置位通知标志。
 */
void USART2_IRQHandler(void)
{
    if (USART2->STATR & USART_FLAG_IDLE) {
        (void)USART2->STATR;
        (void)USART2->DATAR;
        bsp_pi_notify_idle();
    }
}
