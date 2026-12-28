/**
 * @file    bsp_tim.c
 * @brief   基于 RISC-V 64 位 SysTick 的单调微秒级定时器与超时判断模块
 * @author  white
 * @date    2026-12-28
 * @version v1.0.0
 */
#include "bsp_tim.h"
#include "board_config.h"
#include "ch32v20x.h"

/* SysTick 使用 HCLK/8 时钟源，144 MHz 下对应 18 ticks/us */
static uint32_t s_ticks_per_us = (BOARD_SYSCLK_HZ / 8000000UL);

/**
 * @brief  无撕裂读取 64 位硬件 SysTick->CNT 计数器。
 *         通过前后两次读取高 32 位比对，避免 32 位总线上低位进位导致的读数跳变。
 * @return 当前 64 位累计滴答数。
 */
static uint64_t read_systick64(void)
{
    uint32_t hi1, lo, hi2;
    do {
        hi1 = (uint32_t)(SysTick->CNT >> 32);
        lo  = (uint32_t)(SysTick->CNT & 0xFFFFFFFFULL);
        hi2 = (uint32_t)(SysTick->CNT >> 32);
    } while (hi1 != hi2);
    return ((uint64_t)hi1 << 32) | lo;
}

/**
 * @brief  初始化并启动 SysTick 向上计数（时钟源 HCLK/8，不开启中断）。
 */
void bsp_tim_init(void)
{
    bsp_tim_update_clock(SystemCoreClock);
    SysTick->CTLR = 0u;
    SysTick->CNT  = 0u;
    /* bit0=STE(使能计数), bit2=STCLK(0 表示选择 HCLK/8) */
    SysTick->CTLR = 1u;
}

/**
 * @brief  根据当前系统主频重新计算每微秒对应的 SysTick 滴答数。
 * @param  sysclk_hz 当前系统主频 (Hz)，例如 144000000。
 */
void bsp_tim_update_clock(uint32_t sysclk_hz)
{
    uint32_t tpu = sysclk_hz / 8000000UL;
    s_ticks_per_us = (tpu > 0u) ? tpu : 1u;
}

/**
 * @brief  获取上电以来的 32 位单调微秒时间戳（约 71.5 分钟回卷一次）。
 * @return 当前微秒计数 (us)。
 */
uint32_t bsp_tim_us(void)
{
    return (uint32_t)(read_systick64() / (uint64_t)s_ticks_per_us);
}

/**
 * @brief  防回卷判断自 start_us 起是否已流逝至少 duration_us 微秒。
 * @param  start_us    起始微秒时间戳（由 bsp_tim_us() 获取）。
 * @param  duration_us 目标超时时长 (us)。
 * @return 达到或超过 duration_us 返回 true，否则返回 false。
 */
bool bsp_tim_elapsed(uint32_t start_us, uint32_t duration_us)
{
    return (uint32_t)(bsp_tim_us() - start_us) >= duration_us;
}

/**
 * @brief  微秒级阻塞忙等延时（仅用于初始化阶段，禁止在实时主循环中长延时）。
 * @param  us 需要延时的微秒数。
 */
void bsp_tim_delay_us(uint32_t us)
{
    uint32_t start = bsp_tim_us();
    while (!bsp_tim_elapsed(start, us)) {
        /* 忙等至目标微秒数 */
    }
}
