/**
 * @file    app_protocol.h
 * @brief   树莓派与 CH32V203 底板之间 0xAA 0x55 二进制批量同步协议定义与 CRC16 实现
 * @note    所有多字节整型字段均为小端序，与上位机 host/microduck_host/protocol.py 严格一致。
 *          帧格式: [0xAA][0x55][cmd:1B][seq:1B][flags:1B][count:1B][payload:NB][crc16_le:2B]
 * @author  white
 * @date    2026-12-28
 * @version v1.0.0
 */
#ifndef __APP_PROTOCOL_H
#define __APP_PROTOCOL_H

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/* 帧同步头 */
#define PROTO_SOF0               (0xAAu)
#define PROTO_SOF1               (0x55u)

/* 下行命令码 (Pi -> Baseboard) */
#define PROTO_CMD_SYNC_EXCHANGE  (0x01u)  /* 批量下发多颗舵机控制/查询并原子回传 IMU+舵机反馈 */
#define PROTO_CMD_SET_ARM        (0x02u)  /* 解锁(flags=1)或立即上锁(flags=0) */
#define PROTO_CMD_PING_INFO      (0x03u)  /* 查询底板固件版本、主频、IMU 就绪态与通信统计 */

/* 上行应答码 (Baseboard -> Pi) */
#define PROTO_RSP_SYNC_STATE     (0x81u)  /* 对应 SYNC_EXCHANGE 的状态回包 */
#define PROTO_RSP_ARM_ACK        (0x82u)  /* 对应 SET_ARM 的确认回包 */
#define PROTO_RSP_PING_INFO      (0x83u)  /* 对应 PING_INFO 的信息回包 */

/* 命令与状态标志位 */
#define PROTO_CMD_FLAG_TIMEOUT   (0x01u)  /* 下发 S288 时置位 1 s 硬件通信超时保护 */

#define PROTO_STATUS_ARMED       (0x01u)  /* bit0: 底板当前处于解锁状态 */
#define PROTO_STATUS_IMU_READY   (0x02u)  /* bit1: 板载 ICM-42670-P 自检就绪 */
#define PROTO_STATUS_HSE_OK      (0x04u)  /* bit2: 系统时钟锁定在 144 MHz HSE */

#define PROTO_FB_FLAG_VALID      (0x10u)  /* bit4: 本轮该舵机回包 CRC32 校验通过 */
#define PROTO_FB_FLAG_ERROR      (0x20u)  /* bit5: 舵机上报硬件故障码 */
#define PROTO_FB_FLAG_WARNING    (0x40u)  /* bit6: 舵机上报警告码 */

#define PROTO_MAX_SERVOS         (15u)    /* 单帧最多支持的舵机数量 (ID 0..14) */

/** 单颗舵机下行命令负载项 (14 字节，小端紧密打包) */
typedef struct __attribute__((packed)) {
    uint8_t id;          /* 舵机总线 ID (0..14) */
    uint8_t mode;        /* 工作模式: 0=Stop(释放), 1=FOC(闭环控制) */
    int16_t torque_raw;  /* 转子前馈力矩定点: 256000 对应 1 N·m */
    int16_t speed_raw;   /* 转子目标速度定点: 2.56/(2*pi) 对应 1 rad/s */
    int32_t pos_raw;     /* 转子目标位置定点: 32768/(2*pi) 对应 1 rad */
    int16_t kp_raw;      /* 转子位置刚度定点: 1280000 对应 1 */
    int16_t kd_raw;      /* 转子速度阻尼定点: 128000000 对应 1 */
} proto_servo_cmd_t;

/** 单颗舵机上行反馈负载项 (14 字节，小端紧密打包) */
typedef struct __attribute__((packed)) {
    uint8_t  id;           /* 舵机总线 ID (0..14) */
    uint8_t  status;       /* bit0..2=mode, bit3=timeout故障位, bit4=valid, bit5=err, bit6=warn */
    int8_t   case_temp_c;  /* 舵机壳体温度 (°C) */
    uint8_t  vol_raw;      /* 端电压原始值 (实际电压 = vol_raw / 2.0 V) */
    int16_t  torque_raw;   /* 转子实测力矩定点 */
    int16_t  speed_raw;    /* 转子实测速度定点 */
    int32_t  pos_raw;      /* 转子多圈累计位置定点 */
    uint16_t out_pos_warn; /* bit0..12=13-bit输出端绝对编码器 [0..8191], bit13..15=3-bit警告码 */
} proto_servo_fb_t;

/** 上行 IMU 原始采样与批量在线掩码头 (20 字节，小端紧密打包) */
typedef struct __attribute__((packed)) {
    uint32_t timestamp_us; /* MCU 单调微秒时间戳 (采样于本轮舵机轮询结束后) */
    int16_t  ax, ay, az;   /* ICM-42670-P 加速度原始值 (±4 g, 8192 LSB/g) */
    int16_t  gx, gy, gz;   /* ICM-42670-P 陀螺仪原始值 (±500 dps, 65.536 LSB/dps) */
    int16_t  temp_raw;     /* 芯片温度原始值 (实际温度 = 25.0 + temp_raw / 128.0 °C) */
    uint16_t online_mask;  /* 在线位图: bit[id]=1 表示本轮该 ID 回包有效 */
} proto_imu_header_t;

/** PING_INFO 应答负载 (20 字节，小端紧密打包) */
typedef struct __attribute__((packed)) {
    uint16_t fw_version;   /* 固件版本: 高字节为主版本号，低字节为次版本号 */
    uint8_t  imu_whoami;   /* 读取到的 ICM-42670-P WHO_AM_I (正常为 0x67) */
    uint8_t  status_flags; /* 状态位图: PROTO_STATUS_{ARMED, IMU_READY, HSE_OK} */
    uint32_t clock_hz;     /* 当前系统主频 Hz (正常为 144000000) */
    uint32_t requests;     /* 累计舵机请求帧数 */
    uint32_t replies;      /* 累计校验通过的舵机回包数 */
    uint32_t errors;       /* 累计非法请求或舵机超时/错包数 */
} proto_ping_payload_t;

/* 编译期结构体字节长度断言，防止对齐差异破坏二进制线协议 */
_Static_assert(sizeof(proto_servo_cmd_t) == 14, "proto_servo_cmd_t must be 14 bytes");
_Static_assert(sizeof(proto_servo_fb_t) == 14, "proto_servo_fb_t must be 14 bytes");
_Static_assert(sizeof(proto_imu_header_t) == 20, "proto_imu_header_t must be 20 bytes");
_Static_assert(sizeof(proto_ping_payload_t) == 20, "proto_ping_payload_t must be 20 bytes");

/**
 * @brief  计算应用层二进制帧的 CRC16-CCITT 校验值 (poly=0x1021, init=0xFFFF)。
 * @param  data 待校验字节起始地址（通常从帧的 cmd 字段开始，不含 0xAA 0x55）。
 * @param  len  待校验字节长度（不含末尾 2 字节 CRC 本身）。
 * @return 计算得到的 16 位无符号 CRC 校验值。
 */
static inline uint16_t proto_crc16(const uint8_t *data, uint16_t len)
{
    uint16_t crc = 0xFFFFu;
    for (uint16_t i = 0u; i < len; ++i) {
        crc ^= (uint16_t)data[i] << 8;
        for (int b = 0; b < 8; ++b) {
            crc = (crc & 0x8000u)
                ? (uint16_t)((crc << 1) ^ 0x1021u)
                : (uint16_t)(crc << 1);
        }
    }
    return crc;
}

#ifdef __cplusplus
}
#endif

#endif /* __APP_PROTOCOL_H */
