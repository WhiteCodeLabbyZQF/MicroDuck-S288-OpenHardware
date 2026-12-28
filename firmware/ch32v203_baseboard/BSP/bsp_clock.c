/**
 * @file    bsp_clock.c
 * @brief   CH32V203 144 MHz 外部晶振 (HSE) 锁相检测与自动恢复模块
 * @note    WCH-LinkE 调试器在复位/停机过程中可能将时钟切回内部 HSI，导致 4 Mbps
 *          舵机波特率严重漂移；本模块可在运行时无感检测并重新锁回 8 MHz HSE x 18。
 * @author  white
 * @date    2026-12-28
 * @version v1.0.0
 */
#include "bsp_clock.h"
#include "bsp_tim.h"
#include "bsp_uart_servo.h"
#include "bsp_uart_pi.h"
#include "board_config.h"
#include "ch32v20x.h"

#define CLOCK_WANT_CFGR (RCC_SWS_PLL | RCC_PLLSRC_HSE | RCC_PLLMULL18)
#define CLOCK_MASK_CFGR (RCC_SWS | RCC_PLLSRC | RCC_PLLXTPRE | RCC_PLLMULL)

/**
 * @brief  判断当前系统时钟是否稳定锁定在 8 MHz HSE x 18 = 144 MHz。
 * @return true 表示 PLL 源为未分频 HSE、倍频 18 且 HSE 就绪；否则 false。
 */
bool bsp_clock_is_hse_locked(void)
{
    return ((RCC->CFGR0 & CLOCK_MASK_CFGR) == CLOCK_WANT_CFGR) &&
           ((RCC->CTLR & RCC_HSERDY) != 0u);
}

/**
 * @brief  确保系统主频处于 144 MHz HSE；若检测到时钟掉锁，则执行切回 HSI ->
 *         重配 PLL(HSE x 18, APB2/1=144MHz, APB1/2=72MHz) -> 重算 SysTick 与双串口波特率。
 * @return true 表示刚刚完成了一次时钟自愈修复；false 表示原本正常或 HSE 硬件未就绪。
 */
bool bsp_clock_ensure_hse(void)
{
    if (bsp_clock_is_hse_locked()) {
        return false;
    }

    /* 开启 HSE 并带超时等待外部 8 MHz 晶振起振 */
    RCC->CTLR |= RCC_HSEON;
    for (uint32_t t = 0u; t < 200000UL && !(RCC->CTLR & RCC_HSERDY); ++t) { }
    if (!(RCC->CTLR & RCC_HSERDY)) {
        return false;
    }

    /* 必须先切回内部 HSI 再关闭 PLL，随后重新配置分频器与 18 倍频 */
    RCC->CFGR0 &= ~RCC_SW;
    while ((RCC->CFGR0 & RCC_SWS) != 0u) { }

    RCC->CTLR &= ~RCC_PLLON;
    while ((RCC->CTLR & RCC_PLLRDY) != 0u) { }

    RCC->CFGR0 = (RCC->CFGR0 & ~(RCC_HPRE | RCC_PPRE1 | RCC_PPRE2 |
                                 RCC_PLLSRC | RCC_PLLXTPRE | RCC_PLLMULL))
                 | RCC_HPRE_DIV1
                 | RCC_PPRE2_DIV1
                 | RCC_PPRE1_DIV2
                 | RCC_PLLSRC_HSE
                 | RCC_PLLXTPRE_HSE
                 | RCC_PLLMULL18;

    RCC->CTLR |= RCC_PLLON;
    while ((RCC->CTLR & RCC_PLLRDY) == 0u) { }

    RCC->CFGR0 = (RCC->CFGR0 & ~RCC_SW) | RCC_SW_PLL;
    while ((RCC->CFGR0 & RCC_SWS) != RCC_SWS_PLL) { }

    /* 时钟恢复后同步刷新内核主频变量、微秒计时器和两个 UART 的波特率分频 */
    SystemCoreClockUpdate();
    bsp_tim_update_clock(SystemCoreClock);
    bsp_servo_reinit_baud();
    bsp_pi_reinit_baud();
    return true;
}
