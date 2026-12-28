/**
 * @file    bsp_uart_servo.c
 * @brief   宇树 S288 4 Mbps 单线半双工总线驱动（PA9 收发复用 + PA10 U6 方向切换）
 * @note    通过直接操作 GPIO CFGHR 与 USART CTLR1 实现亚微秒级收发翻转，
 *          并内置 0.7V 总线空闲毛刺过滤与帧尾静默早停机制，支撑 14 轴 ~90 Hz 批量轮询。
 * @author  white
 * @date    2026-12-28
 * @version v1.0.0
 */
#include "bsp_uart_servo.h"
#include "bsp_tim.h"
#include "board_config.h"
#include "ch32v20x.h"

/* PA9 在 GPIOA->CFGHR 中占据 bit[7:4] */
#define PA9_CFG_MASK      (15u << 4)
#define PA9_CFG_AF_PP     (11u << 4)   /* 复用推挽输出 (50 MHz) */
#define PA9_CFG_IN_FLOAT  (4u  << 4)   /* 浮空输入 */

static volatile uint16_t s_last_status; /* 最近一次接收期间出现过的 USART STATR 位并集 */
static volatile uint32_t s_last_faults; /* 最近一次接收丢弃的帧错/溢出/噪声字节计数 */

/**
 * @brief  极速切换舵机总线为发送态：关 RX -> 拉高 PA10(U6 A->B) -> 开 TX -> PA9 切复用推挽。
 */
static inline void servo_set_tx(void)
{
    SERVO_USART->CTLR1 &= ~USART_Mode_Rx;
    SERVO_GPIO->BSHR    = SERVO_PIN_DIR;  /* PA10=1: U6 A->B 发送 */
    SERVO_USART->CTLR1 |= USART_Mode_Tx;
    SERVO_GPIO->CFGHR   = (SERVO_GPIO->CFGHR & ~PA9_CFG_MASK) | PA9_CFG_AF_PP;
}

/**
 * @brief  极速切换舵机总线为接收态：PA9 切浮空输入 -> 关 TX 开 RX -> 拉低 PA10(U6 B->A)。
 */
static inline void servo_set_rx(void)
{
    /* 半双工收包必须先释放 PA9 推挽驱动再切方向脚，防止总线瞬时短路 */
    SERVO_GPIO->CFGHR   = (SERVO_GPIO->CFGHR & ~PA9_CFG_MASK) | PA9_CFG_IN_FLOAT;
    SERVO_USART->CTLR1  = (SERVO_USART->CTLR1 & ~USART_Mode_Tx) | USART_Mode_Rx;
    SERVO_GPIO->BCR     = SERVO_PIN_DIR;  /* PA10=0: U6 B->A 接收 */
}

/**
 * @brief  按 144 MHz APB2 时钟重新配置 USART1 为 4.000 Mbps 单线半双工模式。
 */
void bsp_servo_reinit_baud(void)
{
    USART_InitTypeDef cfg = {
        .USART_BaudRate            = SERVO_BAUD,
        .USART_WordLength          = USART_WordLength_8b,
        .USART_StopBits            = USART_StopBits_1,
        .USART_Parity              = USART_Parity_No,
        .USART_Mode                = USART_Mode_Rx,
        .USART_HardwareFlowControl = USART_HardwareFlowControl_None,
    };
    USART_Init(SERVO_USART, &cfg);
    USART_HalfDuplexCmd(SERVO_USART, ENABLE);
    USART_Cmd(SERVO_USART, ENABLE);
}

/**
 * @brief  初始化舵机半双工引脚 (PA9 浮空输入, PA10 推挽输出低电平) 与 USART1。
 */
void bsp_servo_init(void)
{
    GPIO_InitTypeDef io;

    RCC_APB2PeriphClockCmd(RCC_APB2Periph_GPIOA | RCC_APB2Periph_AFIO |
                           RCC_APB2Periph_USART1, ENABLE);

    io.GPIO_Pin   = SERVO_PIN_DATA;
    io.GPIO_Speed = GPIO_Speed_50MHz;
    io.GPIO_Mode  = GPIO_Mode_IN_FLOATING;
    GPIO_Init(SERVO_GPIO, &io);

    io.GPIO_Pin   = SERVO_PIN_DIR;
    io.GPIO_Speed = GPIO_Speed_50MHz;
    io.GPIO_Mode  = GPIO_Mode_Out_PP;
    GPIO_Init(SERVO_GPIO, &io);
    SERVO_GPIO->BCR = SERVO_PIN_DIR;

    bsp_servo_reinit_baud();
}

/**
 * @brief  向 S288 总线发送一帧原始命令，发送完毕等待 TC 后立刻翻转回接收态。
 * @param  data 待发送帧缓冲区（通常为 20 字节 S288 命令）。
 * @param  len  发送字节长度。
 */
void bsp_servo_tx(const uint8_t *data, uint16_t len)
{
    servo_set_tx();
    for (uint16_t i = 0u; i < len; ++i) {
        while (!(SERVO_USART->STATR & USART_FLAG_TXE)) { }
        SERVO_USART->DATAR = data[i];
    }
    while (!(SERVO_USART->STATR & USART_FLAG_TC)) { }
    /* 顺序读 STATR/DATAR 清除发送期间可能残留的 RXNE/错误标志后再切接收 */
    (void)SERVO_USART->STATR;
    (void)SERVO_USART->DATAR;
    servo_set_rx();
}

/**
 * @brief  在指定超时内接收单颗 S288 回包，自动过滤切换瞬间的 FE/NE/ORE 毛刺，
 *         并在收满 >=25 字节且静默 SERVO_RX_SILENCE_US (25 us) 后提前退出。
 * @param  buf        输出接收缓冲区。
 * @param  max_len    接收缓冲区最大容量。
 * @param  timeout_us 总接收超时时长 (us)。
 * @return 实际写入 buf 的有效字节数。
 */
uint16_t bsp_servo_rx(uint8_t *buf, uint16_t max_len, uint32_t timeout_us)
{
    uint16_t count     = 0u;
    uint32_t faults    = 0u;
    uint16_t seen      = 0u;
    uint32_t start     = bsp_tim_us();
    uint32_t last_byte = start;

    while (count < max_len && !bsp_tim_elapsed(start, timeout_us)) {
        uint16_t status = SERVO_USART->STATR;
        seen |= status;
        if (status & USART_FLAG_RXNE) {
            uint8_t byte = (uint8_t)SERVO_USART->DATAR;
            if (status & (USART_FLAG_ORE | USART_FLAG_FE | USART_FLAG_NE)) {
                /* 忽略总线 0.7V 空闲电平等导致的帧错误字节，不污染有效帧 */
                ++faults;
            } else {
                buf[count++] = byte;
                last_byte    = bsp_tim_us();
            }
        } else if (count >= 25u && bsp_tim_elapsed(last_byte, SERVO_RX_SILENCE_US)) {
            /* 兼容完整 26B 帧及丢首字节 25B 帧，收完帧尾静默立即返回节省等待时间 */
            break;
        }
    }

    s_last_status = seen;
    s_last_faults = faults;
    return count;
}

/**
 * @brief  执行一次完整的舵机半双工请求-应答交换（先发后收）。
 * @param  tx         发送帧缓冲区。
 * @param  tx_len     发送字节数。
 * @param  rx         接收缓冲区。
 * @param  rx_max     接收缓冲区容量。
 * @param  timeout_us 接收总超时 (us)。
 * @return 接收到的有效字节数。
 */
uint16_t bsp_servo_exchange(const uint8_t *tx, uint16_t tx_len,
                            uint8_t *rx, uint16_t rx_max, uint32_t timeout_us)
{
    bsp_servo_tx(tx, tx_len);
    return bsp_servo_rx(rx, rx_max, timeout_us);
}

/**
 * @brief  获取最近一次 bsp_servo_rx() 期间观察到的 USART1 STATR 状态并集（供 SWD 诊断）。
 * @return 16 位状态寄存器位图。
 */
uint16_t bsp_servo_last_status(void)
{
    return s_last_status;
}

/**
 * @brief  获取最近一次 bsp_servo_rx() 期间滤除的 ORE/FE/NE 异常字节数（供 SWD 诊断）。
 * @return 累计错误字节数。
 */
uint32_t bsp_servo_last_faults(void)
{
    return s_last_faults;
}
