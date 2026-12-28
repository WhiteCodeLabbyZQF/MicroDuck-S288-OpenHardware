/**
 * @file    drv_icm42670p.c
 * @brief   板载 TDK ICM-42670-P 6 轴 IMU SPI 驱动（±4 g / ±500 dps / 200 Hz 低噪声模式）
 * @author  white
 * @date    2026-12-28
 * @version v1.0.0
 */
#include "drv_icm42670p.h"
#include "bsp_spi_imu.h"
#include "bsp_tim.h"

/* ICM-42670-P Bank 0 关键寄存器地址 */
#define IMU_REG_RESET       (0x02u)  /* SIGNAL_PATH_RESET / 软复位控制 */
#define IMU_REG_TEMP_H      (0x09u)  /* 14B 连续采样首地址：Temp(2)+Accel(6)+Gyro(6) */
#define IMU_REG_PWR         (0x1Fu)  /* PWR_MGMT0：加计与陀螺仪电源模式 */
#define IMU_REG_GYRO        (0x20u)  /* GYRO_CONFIG0：量程与输出率 */
#define IMU_REG_ACCEL       (0x21u)  /* ACCEL_CONFIG0：量程与输出率 */
#define IMU_REG_DATA_READY  (0x39u)  /* INT_STATUS_DRDY：bit0=新数据就绪 */
#define IMU_REG_ID          (0x75u)  /* WHO_AM_I 器件识别寄存器 */

#define IMU_WHO_AM_I        (0x67u)  /* ICM-42670-P 固定出厂 ID */

static volatile uint8_t  s_whoami;   /* 最近一次读回的 WHO_AM_I */
static volatile bool     s_ready;    /* 初始化与回读自检通过标志 */

/**
 * @brief  经 SPI1 读取单个 ICM-42670-P 寄存器（最高位置 1 表示读操作）。
 * @param  reg 7 位寄存器地址。
 * @return 读回的 8 位寄存器值。
 */
static uint8_t imu_read_reg(uint8_t reg)
{
    uint8_t tx[2] = { (uint8_t)(reg | 0x80u), 0x00u };
    uint8_t rx[2] = { 0u };
    bsp_spi_imu_xfer(tx, rx, 2u);
    return rx[1];
}

/**
 * @brief  经 SPI1 写入单个 ICM-42670-P 寄存器。
 * @param  reg 7 位寄存器地址。
 * @param  val 待写入的 8 位寄存器值。
 */
static void imu_write_reg(uint8_t reg, uint8_t val)
{
    uint8_t tx[2] = { reg, val };
    bsp_spi_imu_xfer(tx, 0, 2u);
}

/**
 * @brief  从指定起始寄存器连续突发读取 len 字节，保证 6 轴数据属于同一采样时刻。
 * @param  reg  起始寄存器地址（例如 IMU_REG_TEMP_H）。
 * @param  data 输出数据缓冲区。
 * @param  len  连续读取的字节数。
 */
static void imu_read_burst(uint8_t reg, uint8_t *data, uint16_t len)
{
    bsp_spi_imu_cs(0);
    bsp_spi_imu_byte((uint8_t)(reg | 0x80u));
    for (uint16_t i = 0u; i < len; ++i) {
        data[i] = bsp_spi_imu_byte(0x00u);
    }
    bsp_spi_imu_cs(1);
}

/**
 * @brief  按大端序解码 2 字节为有符号 16 位整数并符号扩展至 int32_t。
 * @param  b 指向高字节在前的 2 字节数组。
 * @return 有符号采样值 [-32768 .. 32767]。
 */
static int32_t be16(const uint8_t *b)
{
    return (int16_t)(((uint16_t)b[0] << 8) | b[1]);
}

/**
 * @brief  初始化并自检 ICM-42670-P：校验 WHO_AM_I=0x67、软复位、配置
 *         ±500 dps / ±4 g / 200 Hz 低噪声模式，并回读 4 个关键寄存器确认配置生效。
 */
void drv_imu_init(void)
{
    s_ready = false;

    s_whoami = imu_read_reg(IMU_REG_ID);
    if (s_whoami != IMU_WHO_AM_I) {
        return;
    }

    imu_write_reg(IMU_REG_RESET, 0x10u);
    bsp_tim_delay_us(3000u);

    imu_write_reg(IMU_REG_GYRO,  0x48u);  /* ±500 deg/s (65.536 LSB/dps), 200 Hz */
    imu_write_reg(IMU_REG_ACCEL, 0x48u);  /* ±4 g (8192 LSB/g), 200 Hz */
    imu_write_reg(IMU_REG_PWR,   0x0Fu);  /* Gyro + Accel 同时工作在低噪声模式 */
    bsp_tim_delay_us(50000u);

    s_ready = (imu_read_reg(IMU_REG_ID) == IMU_WHO_AM_I) &&
              (imu_read_reg(IMU_REG_GYRO) == 0x48u) &&
              (imu_read_reg(IMU_REG_ACCEL) == 0x48u) &&
              ((imu_read_reg(IMU_REG_PWR) & 0x0Fu) == 0x0Fu);
}

/**
 * @brief  查询 IMU 是否已通过初始化与寄存器回读校验。
 * @return true 表示就绪可用。
 */
bool drv_imu_ready(void)
{
    return s_ready;
}

/**
 * @brief  返回最近一次初始化时读取到的 WHO_AM_I 芯片 ID。
 * @return 正常返回 0x67，总线异常时为其他值。
 */
uint8_t drv_imu_whoami(void)
{
    return s_whoami;
}

/**
 * @brief  检查 DRDY 就绪位并在有新样本时突发读取温度、三轴加速度与三轴陀螺仪原始值。
 * @param  sample 输出原始采样结构体指针。
 * @return 成功读到有效新样本返回 true；未就绪或遇到芯片 -32768 无效标记返回 false。
 */
bool drv_imu_read(imu_sample_t *sample)
{
    if (!s_ready || !(imu_read_reg(IMU_REG_DATA_READY) & 0x01u)) {
        return false;
    }

    uint8_t raw[14];
    imu_read_burst(IMU_REG_TEMP_H, raw, (uint16_t)sizeof(raw));

    int32_t ax = be16(raw + 2), ay = be16(raw + 4),  az = be16(raw + 6);
    int32_t gx = be16(raw + 8), gy = be16(raw + 10), gz = be16(raw + 12);

    /* ICM-42670-P 在传感器尚未稳定时会输出 -32768 (0x8000)，必须丢弃 */
    if (ax == -32768 || ay == -32768 || az == -32768 ||
        gx == -32768 || gy == -32768 || gz == -32768) {
        return false;
    }

    sample->temp = be16(raw);
    sample->ax   = ax;
    sample->ay   = ay;
    sample->az   = az;
    sample->gx   = gx;
    sample->gy   = gy;
    sample->gz   = gz;
    return true;
}
