/**
 * @file    app_pi_bridge.h
 * @brief   树莓派串口协议桥接层接口（解析 0xAA 0x55 二进制批量帧及旧版兼容命令）
 * @author  white
 * @date    2026-12-28
 * @version v1.0.0
 */
#ifndef __APP_PI_BRIDGE_H
#define __APP_PI_BRIDGE_H

#ifdef __cplusplus
extern "C" {
#endif

/** 初始化树莓派通信串口 (USART2 @ 921600 bps, DMA 环形接收)。 */
void app_bridge_init(void);

/** 轮询串口接收缓冲，驱动协议解析状态机并向树莓派发送应答帧。 */
void app_bridge_poll(void);

#ifdef __cplusplus
}
#endif

#endif /* __APP_PI_BRIDGE_H */
