/**
 * @file    app_control.h
 * @brief   底板控制核心接口：多舵机 4 Mbps 批量同步、IMU 遥测、500 ms 解锁看门狗与 SWD 调试邮箱
 * @author  white
 * @date    2026-12-28
 * @version v1.0.0
 */
#ifndef __APP_CONTROL_H
#define __APP_CONTROL_H

#include <stdint.h>
#include <stdbool.h>
#include "drv_s288.h"
#include "app_protocol.h"

#ifdef __cplusplus
extern "C" {
#endif

#define TELEMETRY_MAGIC    (0x334B4344UL)  /* "DCK3" 小端魔数，供上位机/SWD 校验邮箱有效性 */
#define TELEMETRY_VERSION  (2u)
#define TELEMETRY_SIZE     (80u)

/**
 * @brief 80 字节遥测快照结构体（供串口文本命令 IMU? 与 WCH-LinkE SWD 邮箱共用）。
 *        采用 guard/end_guard 顺序锁保证外部 SWD 异步读内存时无半帧撕裂。
 */
typedef struct {
    uint32_t guard, magic, version, sample, sample_us, whoami, flags;
    int32_t  ax, ay, az, gx, gy, gz, temp;
    uint32_t requests, replies, errors, armed, clock_hz;
    uint32_t end_guard;
} telemetry_t;

_Static_assert(sizeof(telemetry_t) == TELEMETRY_SIZE, "telemetry_t must be 80 bytes");

/** 初始化应用控制状态（默认上锁）并发布首帧遥测。 */
void app_control_init(void);

/** 非阻塞周期轮询：看门狗自动上锁、IMU 定时采样/掉线重试、SWD 调试探测。 */
void app_control_poll(void);

/**
 * @brief  执行一轮多舵机同步收发并原子采集最新 IMU 状态。
 * @param  cmds      下行舵机命令数组（最多 PROTO_MAX_SERVOS 项）。
 * @param  count     本轮需要轮询的舵机数量。
 * @param  cmd_flags 下行命令标志位（如 PROTO_CMD_FLAG_TIMEOUT）。
 * @param  out_imu   输出：本轮同步完成后的 IMU 状态头与在线掩码。
 * @param  out_fbs   输出：与 cmds 一一对应的舵机反馈数组。
 * @return 本轮 CRC32 校验通过的舵机在线位图 (bit[id]=1 表示在线)。
 */
uint16_t app_control_sync_exchange(const proto_servo_cmd_t *cmds, uint8_t count, uint8_t cmd_flags,
                                   proto_imu_header_t *out_imu, proto_servo_fb_t *out_fbs);

/**
 * @brief  向后兼容的 20 字节原生 S288 单帧透传接口。
 * @param  cmd   输入 20 字节原生 S288 命令帧。
 * @param  reply 输出 26 字节原生 S288 反馈帧缓冲区。
 * @return 成功返回 26 (S288_FBK_LEN)，校验失败或超时返回 0。
 */
uint16_t app_control_servo_forward(const uint8_t *cmd, uint8_t *reply);

/** 设置底板解锁/上锁状态；解锁时会刷新 500 ms 看门狗起点。 */
void     app_control_set_armed(bool armed);

/** 返回当前底板是否处于解锁状态。 */
bool     app_control_is_armed(void);

/** 组合当前 ARMED / IMU_READY / HSE_OK 状态位图。 */
uint8_t  app_control_status_flags(void);

/** 填充 PING_INFO 应答负载（版本号、WHO_AM_I、主频、收发计数）。 */
void     app_control_fill_ping(proto_ping_payload_t *out);

/** 返回内部最新遥测快照只读指针。 */
const telemetry_t *app_control_telemetry(void);

#ifdef __cplusplus
}
#endif

#endif /* __APP_CONTROL_H */
