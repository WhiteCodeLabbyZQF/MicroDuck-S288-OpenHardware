/**
 * @file    main.c
 * @brief   MicroDuck V1 底板固件启动入口、板级外设初始化与非阻塞主事件循环
 * @author  white
 * @date    2026-12-28
 * @version v1.0.0
 */
#include "board_config.h"
#include "bsp_clock.h"
#include "bsp_tim.h"
#include "bsp_uart_servo.h"
#include "bsp_spi_imu.h"
#include "drv_icm42670p.h"
#include "app_control.h"
#include "app_pi_bridge.h"
#include "ch32v20x.h"

/**
 * @brief  底板固件主入口函数。
 *         依次完成时钟同步、SysTick/UART/SPI 外设初始化、HSE 锁定自愈、
 *         ICM-42670-P 传感器初始化与默认上锁控制态建立，随后进入无限非阻塞轮询。
 * @return 不返回（嵌入式主循环）。
 */
int main(void)
{
    SystemCoreClockUpdate();

    /* 1. 初始化微秒计时基准、4 Mbps 舵机总线、IMU SPI1 及树莓派 UART2 桥接层 */
    bsp_tim_init();
    bsp_servo_init();
    bsp_spi_imu_init();
    app_bridge_init();

    /* 2. 强制核验并锁定 8 MHz HSE x 18 = 144 MHz，防止调试器复位后回退 HSI */
    bsp_clock_ensure_hse();

    /* 3. 等待电源与传感器上电稳定 (15 ms) 后配置板载 ICM-42670-P */
    bsp_tim_delay_us(15000u);
    drv_imu_init();

    /* 4. 建立应用控制层初始态（默认上锁，发布首帧 SWD 遥测邮箱） */
    app_control_init();

    /* 5. 非阻塞主事件循环：看门狗/IMU/SWD 轮询 + 树莓派二进制协议收发 */
    for (;;) {
        app_control_poll();
        app_bridge_poll();
    }
}
