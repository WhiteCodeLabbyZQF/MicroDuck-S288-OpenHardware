/**
 * @file    ch32v20x_it.h
 * @brief   USART2 IDLE 等中断服务入口
 * @author  white
 * @date    2026-12-28
 * @version v1.0.0
 */
#ifndef __CH32V20X_IT_H
#define __CH32V20X_IT_H

#ifdef __cplusplus
extern "C" {
#endif

void NMI_Handler(void);
void HardFault_Handler(void);
void USART2_IRQHandler(void);

#ifdef __cplusplus
}
#endif

#endif /* __CH32V20X_IT_H */
