/**
 * @file    bsp_tim.h
 * @brief   基于 64 位 SysTick 的微秒级单调计时器接口
 * @author  white
 * @date    2026-12-28
 * @version v1.0.0
 */
#ifndef __BSP_TIM_H
#define __BSP_TIM_H

#include <stdint.h>
#include <stdbool.h>

#ifdef __cplusplus
extern "C" {
#endif

/** 初始化 SysTick 为 HCLK/8 向上计数。 */
void     bsp_tim_init(void);

/** 在系统主频切换后更新每微秒对应的滴答数。 */
void     bsp_tim_update_clock(uint32_t sysclk_hz);

/** 返回 32 位单调微秒时间戳 (us)。 */
uint32_t bsp_tim_us(void);

/** 防回卷判断自 start_us 起是否已经过 duration_us 微秒。 */
bool     bsp_tim_elapsed(uint32_t start_us, uint32_t duration_us);

/** 阻塞忙等延时指定微秒数（仅用于初始化短等待）。 */
void     bsp_tim_delay_us(uint32_t us);

#ifdef __cplusplus
}
#endif

#endif /* __BSP_TIM_H */
