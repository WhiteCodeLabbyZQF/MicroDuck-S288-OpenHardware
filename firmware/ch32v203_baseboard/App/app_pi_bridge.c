/**
 * @file    app_pi_bridge.c
 * @brief   树莓派串口多协议解析状态机实现（主线 0xAA 0x55 批量同步 + 兼容文本与 20B 透传）
 * @author  white
 * @date    2026-12-28
 * @version v1.0.0
 */
#include "app_pi_bridge.h"
#include "app_control.h"
#include "app_protocol.h"
#include "bsp_tim.h"
#include "bsp_uart_pi.h"
#include "board_config.h"
#include "drv_s288.h"

#include <string.h>

/* 最大下行帧: 6B 头 + 15 * 14B 舵机命令 + 2B CRC16 = 218 B */
#define PROTO_RX_MAX_LEN  (6u + PROTO_MAX_SERVOS * sizeof(proto_servo_cmd_t) + 2u)
/* 最大上行帧: 6B 头 + 20B IMU 头 + 15 * 14B 舵机反馈 + 2B CRC16 = 238 B */
#define PROTO_TX_MAX_LEN  (6u + sizeof(proto_imu_header_t) + PROTO_MAX_SERVOS * sizeof(proto_servo_fb_t) + 2u)

/** 串口字节流解析状态枚举 */
typedef enum {
    PARSE_IDLE = 0,    /* 空闲态：同时监听 0xAA 协议头、0xFE 透传头与 ASCII 文本命令 */
    PARSE_PROTO_SOF1,  /* 已收到 0xAA，等待 0x55 */
    PARSE_PROTO_HDR,   /* 正在收集 cmd/seq/flags/count 共 4 字节头 */
    PARSE_PROTO_BODY,  /* 正在收集负载与末尾 2 字节 CRC16 */
    PARSE_S288_SOF1,   /* 已收到旧版透传 0xFE，等待 0xEE */
    PARSE_S288_BODY    /* 正在收集 20 字节原生 S288 帧剩余字节 */
} parse_state_t;

static uint8_t s_tx_buf[PROTO_TX_MAX_LEN];

/**
 * @brief  封装 0xAA 0x55 应答帧、追加小端 CRC16-CCITT 并经 USART2 发回树莓派。
 * @param  rsp_cmd     应答命令码 (PROTO_RSP_*)。
 * @param  seq         与请求帧一致的 8 位递增序号。
 * @param  flags       底板当前状态标志位图 (PROTO_STATUS_*)。
 * @param  count       有效舵机反馈条目数（非 SYNC 帧为 0）。
 * @param  payload     负载数据指针（payload_len 为 0 时可为 NULL）。
 * @param  payload_len 负载字节长度。
 */
static void send_proto_frame(uint8_t rsp_cmd, uint8_t seq, uint8_t flags, uint8_t count,
                             const uint8_t *payload, uint16_t payload_len)
{
    uint16_t pos = 0u;
    s_tx_buf[pos++] = PROTO_SOF0;
    s_tx_buf[pos++] = PROTO_SOF1;
    s_tx_buf[pos++] = rsp_cmd;
    s_tx_buf[pos++] = seq;
    s_tx_buf[pos++] = flags;
    s_tx_buf[pos++] = count;
    if (payload_len > 0u) {
        memcpy(s_tx_buf + pos, payload, payload_len);
        pos = (uint16_t)(pos + payload_len);
    }
    uint16_t crc = proto_crc16(s_tx_buf + 2, (uint16_t)(pos - 2u));
    s_tx_buf[pos++] = (uint8_t)(crc & 0xFFu);
    s_tx_buf[pos++] = (uint8_t)((crc >> 8) & 0xFFu);
    bsp_pi_tx(s_tx_buf, pos);
}

/**
 * @brief  校验完整 0xAA 0x55 下行帧的 CRC16 并分发至控制核心。
 * @param  frame 完整接收帧缓冲（含帧头与末尾 CRC16）。
 * @param  len   整帧字节数（至少 8 字节）。
 */
static void handle_proto_frame(const uint8_t *frame, uint16_t len)
{
    if (len < 8u) {
        return;
    }
    uint16_t rx_crc   = (uint16_t)frame[len - 2u] | ((uint16_t)frame[len - 1u] << 8);
    uint16_t calc_crc = proto_crc16(frame + 2, (uint16_t)(len - 4u));
    if (rx_crc != calc_crc) {
        return;
    }

    uint8_t cmd   = frame[2];
    uint8_t seq   = frame[3];
    uint8_t flags = frame[4];
    uint8_t count = frame[5];

    if (cmd == PROTO_CMD_SYNC_EXCHANGE && count <= PROTO_MAX_SERVOS) {
        proto_servo_cmd_t  cmds[PROTO_MAX_SERVOS];
        proto_servo_fb_t   fbs[PROTO_MAX_SERVOS];
        proto_imu_header_t imu;

        if (count > 0u) {
            memcpy(cmds, frame + 6, (size_t)count * sizeof(proto_servo_cmd_t));
        }
        app_control_sync_exchange(cmds, count, flags, &imu, fbs);

        uint8_t  payload[sizeof(proto_imu_header_t) + PROTO_MAX_SERVOS * sizeof(proto_servo_fb_t)];
        uint16_t plen = (uint16_t)sizeof(proto_imu_header_t);
        memcpy(payload, &imu, sizeof(proto_imu_header_t));
        if (count > 0u) {
            uint16_t fbytes = (uint16_t)((size_t)count * sizeof(proto_servo_fb_t));
            memcpy(payload + plen, fbs, fbytes);
            plen = (uint16_t)(plen + fbytes);
        }
        send_proto_frame(PROTO_RSP_SYNC_STATE, seq, app_control_status_flags(), count, payload, plen);
    } else if (cmd == PROTO_CMD_SET_ARM) {
        app_control_set_armed(flags != 0u);
        send_proto_frame(PROTO_RSP_ARM_ACK, seq, app_control_status_flags(), 0u, 0, 0u);
    } else if (cmd == PROTO_CMD_PING_INFO) {
        proto_ping_payload_t ping;
        app_control_fill_ping(&ping);
        send_proto_frame(PROTO_RSP_PING_INFO, seq, app_control_status_flags(), 0u,
                         (const uint8_t *)&ping, (uint16_t)sizeof(ping));
    }
}

/**
 * @brief  初始化树莓派串口通信硬件及桥接层。
 */
void app_bridge_init(void)
{
    bsp_pi_init();
}

/**
 * @brief  非阻塞轮询 USART2 DMA 缓冲并驱动协议解析状态机。
 *         - 主路径：解析 0xAA 0x55 二进制协议帧（SYNC/ARM/PING）；
 *         - 兼容路径：支持旧版 20B 0xFE 0xEE 原生 S288 透传及 ASCII 命令 (IMU?/IMU+/IMU-/ARM+/ARM-)；
 *         - 超时保护：任意半截帧停顿超过 15 ms 自动复位回空闲态，防止错位锁死。
 */
void app_bridge_poll(void)
{
    static parse_state_t s_state = PARSE_IDLE;
    static uint8_t       s_proto_buf[PROTO_RX_MAX_LEN];
    static uint16_t      s_proto_pos;
    static uint16_t      s_proto_expected;
    static uint8_t       s_s288_buf[S288_CMD_LEN];
    static uint16_t      s_s288_pos;
    static char          s_text[4];
    static uint8_t       s_text_len;
    static uint32_t      s_byte_time;
    static bool          s_stream;
    static uint32_t      s_last_stream_us;

    /* 半截帧超时作废，确保链路干扰后快速恢复同步 */
    if ((s_state != PARSE_IDLE || s_text_len > 0u) &&
        bsp_tim_elapsed(s_byte_time, BRIDGE_FRAME_TIMEOUT_US)) {
        s_state    = PARSE_IDLE;
        s_text_len = 0u;
    }

    uint8_t  chunk[128];
    uint16_t n = bsp_pi_read(chunk, sizeof(chunk));

    for (uint16_t k = 0u; k < n; ++k) {
        uint8_t b = chunk[k];
        s_byte_time = bsp_tim_us();

        switch (s_state) {
        case PARSE_IDLE:
            if (b == PROTO_SOF0) {
                s_proto_buf[0] = b;
                s_proto_pos    = 1u;
                s_text_len     = 0u;
                s_state        = PARSE_PROTO_SOF1;
            } else if (b == 0xFEu) {
                s_s288_buf[0] = b;
                s_s288_pos    = 1u;
                s_text_len    = 0u;
                s_state       = PARSE_S288_SOF1;
            } else if (b == '\n') {
                /* 兼容旧版 4 字符 ASCII 调试指令 */
                if (s_text_len == 4u && s_text[0] == 'I' && s_text[1] == 'M' && s_text[2] == 'U') {
                    s_stream = (s_text[3] == '+');
                    if (s_text[3] == '?') {
                        const telemetry_t *t = app_control_telemetry();
                        bsp_pi_tx((const uint8_t *)t, (uint16_t)sizeof(*t));
                    }
                } else if (s_text_len == 4u && s_text[0] == 'A' && s_text[1] == 'R' &&
                           s_text[2] == 'M' && (s_text[3] == '+' || s_text[3] == '-')) {
                    app_control_set_armed(s_text[3] == '+');
                }
                s_text_len = 0u;
            } else if (s_text_len < 4u) {
                s_text[s_text_len++] = (char)b;
            } else {
                s_text[0] = s_text[1];
                s_text[1] = s_text[2];
                s_text[2] = s_text[3];
                s_text[3] = (char)b;
            }
            break;

        case PARSE_PROTO_SOF1:
            if (b == PROTO_SOF1) {
                s_proto_buf[1] = b;
                s_proto_pos    = 2u;
                s_state        = PARSE_PROTO_HDR;
            } else if (b != PROTO_SOF0) {
                /* 若连续出现 0xAA 则留在 SOF1，避免漏掉 0xAA 0xAA 0x55 有效帧 */
                s_state = PARSE_IDLE;
            }
            break;

        case PARSE_PROTO_HDR:
            s_proto_buf[s_proto_pos++] = b;
            if (s_proto_pos == 6u) {
                uint8_t cmd   = s_proto_buf[2];
                uint8_t count = s_proto_buf[5];
                if (cmd == PROTO_CMD_SYNC_EXCHANGE && count <= PROTO_MAX_SERVOS) {
                    s_proto_expected = (uint16_t)(6u + (uint16_t)count * sizeof(proto_servo_cmd_t) + 2u);
                    s_state          = PARSE_PROTO_BODY;
                } else if (cmd == PROTO_CMD_SET_ARM || cmd == PROTO_CMD_PING_INFO) {
                    s_proto_expected = 8u;
                    s_state          = PARSE_PROTO_BODY;
                } else {
                    s_state = PARSE_IDLE;
                }
            }
            break;

        case PARSE_PROTO_BODY:
            s_proto_buf[s_proto_pos++] = b;
            if (s_proto_pos >= s_proto_expected) {
                s_stream = false;
                handle_proto_frame(s_proto_buf, s_proto_expected);
                s_state = PARSE_IDLE;
            }
            break;

        case PARSE_S288_SOF1:
            if (b == 0xEEu) {
                s_s288_buf[1] = b;
                s_s288_pos    = 2u;
                s_state       = PARSE_S288_BODY;
            } else if (b != 0xFEu) {
                s_state = PARSE_IDLE;
            }
            break;

        case PARSE_S288_BODY:
            s_s288_buf[s_s288_pos++] = b;
            if (s_s288_pos == S288_CMD_LEN) {
                s_stream = false;
                uint8_t reply[S288_FBK_LEN];
                if (app_control_servo_forward(s_s288_buf, reply) == S288_FBK_LEN) {
                    bsp_pi_tx(reply, S288_FBK_LEN);
                }
                s_state = PARSE_IDLE;
            }
            break;
        }
    }

    /* 兼容模式：若上位机发送了 IMU+，则按 50 Hz (20 ms) 主动推流 80B 遥测结构 */
    if (s_stream && bsp_tim_elapsed(s_last_stream_us, 20000u)) {
        s_last_stream_us = bsp_tim_us();
        const telemetry_t *t = app_control_telemetry();
        bsp_pi_tx((const uint8_t *)t, (uint16_t)sizeof(*t));
    }
}
