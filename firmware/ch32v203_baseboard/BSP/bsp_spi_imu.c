/**
 * @file    bsp_spi_imu.c
 * @brief   板载 ICM-42670-P 专用 SPI1 (4.5 MHz, Mode 0) 与 PA4 软件片选板级驱动
 * @author  white
 * @date    2026-12-28
 * @version v1.0.0
 */
#include "bsp_spi_imu.h"
#include "board_config.h"
#include "ch32v20x.h"

/**
 * @brief  初始化 SPI1 外设及相关 GPIO（PA4=CS, PA5=SCK, PA6=MISO, PA7=MOSI）。
 *         工作在主机全双工 Mode 0 (CPOL=0, CPHA=0)，32 分频对应 144/32 = 4.5 MHz。
 */
void bsp_spi_imu_init(void)
{
    GPIO_InitTypeDef io;

    RCC_APB2PeriphClockCmd(RCC_APB2Periph_GPIOA | RCC_APB2Periph_SPI1, ENABLE);

    /* PA4 = 软件片选（推挽输出，默认拉高释放从机） */
    io.GPIO_Pin   = IMU_PIN_CS;
    io.GPIO_Speed = GPIO_Speed_50MHz;
    io.GPIO_Mode  = GPIO_Mode_Out_PP;
    GPIO_Init(IMU_SPI_GPIO, &io);
    GPIO_SetBits(IMU_SPI_GPIO, IMU_PIN_CS);

    /* PA5 = SCK, PA7 = MOSI（复用推挽）；PA6 = MISO（浮空输入） */
    io.GPIO_Pin   = IMU_PIN_SCK | IMU_PIN_MOSI;
    io.GPIO_Speed = GPIO_Speed_50MHz;
    io.GPIO_Mode  = GPIO_Mode_AF_PP;
    GPIO_Init(IMU_SPI_GPIO, &io);

    io.GPIO_Pin   = IMU_PIN_MISO;
    io.GPIO_Speed = GPIO_Speed_50MHz;
    io.GPIO_Mode  = GPIO_Mode_IN_FLOATING;
    GPIO_Init(IMU_SPI_GPIO, &io);

    SPI_InitTypeDef spi = {
        .SPI_Direction         = SPI_Direction_2Lines_FullDuplex,
        .SPI_Mode              = SPI_Mode_Master,
        .SPI_DataSize          = SPI_DataSize_8b,
        .SPI_CPOL              = SPI_CPOL_Low,
        .SPI_CPHA              = SPI_CPHA_1Edge,
        .SPI_NSS               = SPI_NSS_Soft,
        .SPI_BaudRatePrescaler = SPI_BaudRatePrescaler_32,   /* 144 MHz / 32 = 4.5 MHz */
        .SPI_FirstBit          = SPI_FirstBit_MSB,
        .SPI_CRCPolynomial     = 7,
    };
    SPI_Init(IMU_SPI, &spi);
    SPI_NSSInternalSoftwareConfig(IMU_SPI, SPI_NSSInternalSoft_Set);
    SPI_Cmd(IMU_SPI, ENABLE);
}

/**
 * @brief  SPI1 单字节阻塞全双工收发（不操作片选脚，供连续 burst 传输使用）。
 * @param  byte 待发送的 1 字节数据。
 * @return 同时移入接收寄存器的 1 字节数据。
 */
uint8_t bsp_spi_imu_byte(uint8_t byte)
{
    while (!(IMU_SPI->STATR & SPI_I2S_FLAG_TXE)) { }
    IMU_SPI->DATAR = byte;
    while (!(IMU_SPI->STATR & SPI_I2S_FLAG_RXNE)) { }
    return (uint8_t)IMU_SPI->DATAR;
}

/**
 * @brief  控制 IMU 软件片选引脚 PA4 电平。
 * @param  level 0=拉低选中 IMU，非 0=拉高释放 IMU。
 */
void bsp_spi_imu_cs(uint8_t level)
{
    if (level) {
        GPIO_SetBits(IMU_SPI_GPIO, IMU_PIN_CS);
    } else {
        GPIO_ResetBits(IMU_SPI_GPIO, IMU_PIN_CS);
    }
}

/**
 * @brief  带自动片选控制的 SPI1 批量全双工收发。
 * @param  tx  发送缓冲区指针；若为 NULL 则自动发送 0x00 哑字节。
 * @param  rx  接收缓冲区指针；若为 NULL 则丢弃读回字节。
 * @param  len 传输字节长度。
 */
void bsp_spi_imu_xfer(const uint8_t *tx, uint8_t *rx, uint16_t len)
{
    bsp_spi_imu_cs(0);
    for (uint16_t i = 0u; i < len; ++i) {
        uint8_t b = bsp_spi_imu_byte(tx ? tx[i] : 0x00u);
        if (rx) {
            rx[i] = b;
        }
    }
    bsp_spi_imu_cs(1);
}
