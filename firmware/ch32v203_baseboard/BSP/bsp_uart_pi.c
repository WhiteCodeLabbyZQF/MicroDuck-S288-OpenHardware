/**
 * @file    bsp_uart_pi.c
 * @brief   树莓派通信串口 USART2 (921600 bps) 循环 DMA 接收与 IDLE 中断板级驱动
 * @author  white
 * @date    2026-12-28
 * @version v1.0.0
 */
#include "bsp_uart_pi.h"
#include "board_config.h"
#include "ch32v20x.h"

#define PI_RX_MASK  (PI_RX_BUF_SIZE - 1u)

static uint8_t           s_rx_buf[PI_RX_BUF_SIZE]; /* DMA1_Ch6 循环写入的 1024B 环形缓冲 */
static volatile uint16_t s_read_idx;               /* 软件消费读指针 */
static volatile bool     s_idle_flag;              /* USART2 IDLE 中断触发标志 */

/**
 * @brief  按当前 APB1 时钟重新配置 USART2 波特率 (921600 bps 8N1) 及 DMA/IDLE 使能。
 *         当 bsp_clock_ensure_hse() 修复系统时钟后会调用本函数修正波特率。
 */
void bsp_pi_reinit_baud(void)
{
    USART_InitTypeDef cfg = {
        .USART_BaudRate            = PI_BAUD,
        .USART_WordLength          = USART_WordLength_8b,
        .USART_StopBits            = USART_StopBits_1,
        .USART_Parity              = USART_Parity_No,
        .USART_Mode                = USART_Mode_Tx | USART_Mode_Rx,
        .USART_HardwareFlowControl = USART_HardwareFlowControl_None,
    };
    USART_Init(PI_USART, &cfg);
    USART_DMACmd(PI_USART, USART_DMAReq_Rx, ENABLE);
    USART_ITConfig(PI_USART, USART_IT_IDLE, ENABLE);
    USART_Cmd(PI_USART, ENABLE);
}

/**
 * @brief  初始化 USART2 引脚 (PA2=TX, PA3=RX)、DMA1_Channel6 环形接收及 NVIC 中断。
 */
void bsp_pi_init(void)
{
    GPIO_InitTypeDef io;

    RCC_APB2PeriphClockCmd(RCC_APB2Periph_GPIOA | RCC_APB2Periph_AFIO, ENABLE);
    RCC_APB1PeriphClockCmd(RCC_APB1Periph_USART2, ENABLE);
    RCC_AHBPeriphClockCmd(RCC_AHBPeriph_DMA1, ENABLE);

    io.GPIO_Pin   = PI_PIN_TX;
    io.GPIO_Speed = GPIO_Speed_50MHz;
    io.GPIO_Mode  = GPIO_Mode_AF_PP;
    GPIO_Init(PI_GPIO, &io);

    io.GPIO_Pin   = PI_PIN_RX;
    io.GPIO_Speed = GPIO_Speed_50MHz;
    io.GPIO_Mode  = GPIO_Mode_IN_FLOATING;
    GPIO_Init(PI_GPIO, &io);

    /* 配置 DMA1_Channel6 持续将 USART2->DATAR 搬运至循环缓冲，避免高速率丢字节 */
    DMA_InitTypeDef rx = {
        .DMA_PeripheralBaseAddr = (uint32_t)&PI_USART->DATAR,
        .DMA_MemoryBaseAddr     = (uint32_t)s_rx_buf,
        .DMA_DIR                = DMA_DIR_PeripheralSRC,
        .DMA_BufferSize         = PI_RX_BUF_SIZE,
        .DMA_PeripheralInc      = DMA_PeripheralInc_Disable,
        .DMA_MemoryInc          = DMA_MemoryInc_Enable,
        .DMA_PeripheralDataSize = DMA_PeripheralDataSize_Byte,
        .DMA_MemoryDataSize     = DMA_MemoryDataSize_Byte,
        .DMA_Mode               = DMA_Mode_Circular,
        .DMA_Priority           = DMA_Priority_High,
        .DMA_M2M                = DMA_M2M_Disable,
    };
    DMA_Init(PI_DMA, &rx);
    DMA_Cmd(PI_DMA, ENABLE);

    s_read_idx  = 0u;
    s_idle_flag = false;

    bsp_pi_reinit_baud();

    NVIC_InitTypeDef nvic = {
        .NVIC_IRQChannel                   = USART2_IRQn,
        .NVIC_IRQChannelPreemptionPriority = 0,
        .NVIC_IRQChannelSubPriority        = 0,
        .NVIC_IRQChannelCmd                = ENABLE,
    };
    NVIC_Init(&nvic);
}

/**
 * @brief  向树莓派串口阻塞发送一段二进制数据。
 * @param  data 待发送字节起始地址。
 * @param  len  待发送字节长度。
 */
void bsp_pi_tx(const uint8_t *data, uint16_t len)
{
    for (uint16_t i = 0u; i < len; ++i) {
        while (!(PI_USART->STATR & USART_FLAG_TXE)) { }
        PI_USART->DATAR = data[i];
    }
}

/**
 * @brief  查询 DMA 循环接收缓冲区中当前未读取的字节数。
 * @return 可读取字节数 [0 .. PI_RX_BUF_SIZE - 1]。
 */
uint16_t bsp_pi_available(void)
{
    uint16_t head = (uint16_t)((PI_RX_BUF_SIZE - DMA_GetCurrDataCounter(PI_DMA)) & PI_RX_MASK);
    return (uint16_t)((head - s_read_idx) & PI_RX_MASK);
}

/**
 * @brief  非阻塞地从 DMA 环形缓冲区读出最多 max_len 字节至调用方缓冲区。
 * @param  buf     目标输出缓冲区。
 * @param  max_len 本次最多读取的字节数。
 * @return 实际读出的字节数。
 */
uint16_t bsp_pi_read(uint8_t *buf, uint16_t max_len)
{
    uint16_t n = 0u;
    while (n < max_len && bsp_pi_available() > 0u) {
        buf[n++]   = s_rx_buf[s_read_idx];
        s_read_idx = (uint16_t)((s_read_idx + 1u) & PI_RX_MASK);
    }
    return n;
}

/**
 * @brief  查询是否发生过串口空闲帧尾事件。
 * @return true 表示有待处理的 IDLE 通知。
 */
bool bsp_pi_idle_flag(void)
{
    return s_idle_flag;
}

/**
 * @brief  清除串口空闲事件标志。
 */
void bsp_pi_clear_idle(void)
{
    s_idle_flag = false;
}

/**
 * @brief  由 USART2_IRQHandler 在检测到 IDLE 中断时调用，置位空闲标志。
 */
void bsp_pi_notify_idle(void)
{
    s_idle_flag = true;
}
