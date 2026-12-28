/**
 * @file    bsp_clock.h
 * @brief   MicroDuck 底板固件底层实现
 * @author  white
 * @date    2026-12-28
 * @version v1.0.0
 */
#ifndef __BSP_CLOCK_H
#define __BSP_CLOCK_H

#include <stdbool.h>

#ifdef __cplusplus
extern "C" {
#endif

/**
 * @brief  检查当前系统时钟是否锁定在 8 MHz HSE x 18 = 144 MHz；
 *         若被调试器改写，则自动切回 144 MHz HSE 并重配 SysTick/USART1/USART2。
 * @return true 表示时钟曾被修复（需要调用方知悉），false 表示本来就正常。
 */
bool bsp_clock_ensure_hse(void);

/** 返回当前是否稳定锁定在 144 MHz HSE。 */
bool bsp_clock_is_hse_locked(void);

#ifdef __cplusplus
}
#endif

#endif /* __BSP_CLOCK_H */
