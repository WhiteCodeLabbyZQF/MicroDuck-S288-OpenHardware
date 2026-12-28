/**
 * @file    drv_s288.c
 * @brief   宇树 S288 舵机 20 字节命令打包、26 字节反馈解析与字序 CRC32 校验实现
 * @note    严格遵循 unitreerobotics/digital_servo 协议规范（手册 p.7-10），
 *          并支持 0.7V 总线空闲吞掉首字节 0xFC 时的 25 字节帧无损恢复。
 * @author  white
 * @date    2026-12-28
 * @version v1.0.0
 */
#include "drv_s288.h"

/**
 * @brief  按小端序读取 4 字节为 32 位无符号字。
 * @param  p 指向至少 4 字节的输入缓冲。
 * @return 小端 32 位无符号整数。
 */
static uint32_t le32(const uint8_t *p)
{
    return (uint32_t)p[0]
         | ((uint32_t)p[1] << 8)
         | ((uint32_t)p[2] << 16)
         | ((uint32_t)p[3] << 24);
}

/**
 * @brief  计算宇树 S288 专用字序 CRC32（小端 32 位字输入，MSB-first，多项式 0x04C11DB7，初值 0xFFFFFFFF）。
 * @param  data 待校验数据起始地址（长度必须为 4 的整数倍：命令 16B，反馈 20B）。
 * @param  len  待校验字节长度。
 * @return 计算得到的 32 位 CRC 校验值。
 */
uint32_t drv_s288_crc(const uint8_t *data, uint16_t len)
{
    uint32_t crc = 0xFFFFFFFFUL;
    for (uint16_t i = 0u; i < len; i += 4u) {
        crc ^= le32(data + i);
        for (int bit = 0; bit < 32; ++bit) {
            crc = (crc << 1) ^ ((crc & 0x80000000UL) ? 0x04C11DB7UL : 0UL);
        }
    }
    return crc;
}

/**
 * @brief  打包一帧 20 字节原生 S288 舵机控制/查询命令（含帧头 0xFE 0xEE 与末尾 4B CRC32）。
 * @param  cmd     输出 20 字节命令帧缓冲区。
 * @param  id      目标舵机 ID (0..14)。
 * @param  mode    工作模式 (0=S288_MODE_LOCK 释放, 1=S288_MODE_FOC 闭环)。
 * @param  timeout 是否启用舵机内部 1 s 通信超时保护位 (bit7)。
 * @param  torque  转子前馈力矩定点值。
 * @param  speed   转子目标角速度定点值。
 * @param  pos     转子目标累计位置定点值。
 * @param  kp      转子位置刚度定点值。
 * @param  kd      转子速度阻尼定点值。
 */
void drv_s288_pack(uint8_t cmd[S288_CMD_LEN], uint8_t id, uint8_t mode, bool timeout,
                   int16_t torque, int16_t speed, int32_t pos, int16_t kp, int16_t kd)
{
    cmd[0]  = 0xFEu;
    cmd[1]  = 0xEEu;
    cmd[2]  = (uint8_t)((id & 0x0Fu) | ((mode & 0x07u) << 4) | (timeout ? 0x80u : 0x00u));
    cmd[3]  = 0x00u;

    cmd[4]  = (uint8_t)(torque & 0xFF);
    cmd[5]  = (uint8_t)((torque >> 8) & 0xFF);
    cmd[6]  = (uint8_t)(speed & 0xFF);
    cmd[7]  = (uint8_t)((speed >> 8) & 0xFF);
    cmd[8]  = (uint8_t)(pos & 0xFF);
    cmd[9]  = (uint8_t)((pos >> 8) & 0xFF);
    cmd[10] = (uint8_t)((pos >> 16) & 0xFF);
    cmd[11] = (uint8_t)((pos >> 24) & 0xFF);
    cmd[12] = (uint8_t)(kp & 0xFF);
    cmd[13] = (uint8_t)((kp >> 8) & 0xFF);
    cmd[14] = (uint8_t)(kd & 0xFF);
    cmd[15] = (uint8_t)((kd >> 8) & 0xFF);

    uint32_t crc = drv_s288_crc(cmd, 16u);
    cmd[16] = (uint8_t)(crc & 0xFFu);
    cmd[17] = (uint8_t)((crc >> 8) & 0xFFu);
    cmd[18] = (uint8_t)((crc >> 16) & 0xFFu);
    cmd[19] = (uint8_t)((crc >> 24) & 0xFFu);
}

/**
 * @brief  校验 26 字节 S288 反馈帧帧头 (0xFC 0xEE) 与 CRC32，并解码为结构化反馈。
 * @param  buf 输入原始帧缓冲区。
 * @param  len 输入字节数（必须等于 S288_FBK_LEN=26）。
 * @param  fb  可选输出结构体指针；为 NULL 时仅作合法性校验。
 * @return 帧头与 CRC32 校验均通过返回 true，否则返回 false。
 */
bool drv_s288_parse(const uint8_t *buf, uint16_t len, s288_feedback_t *fb)
{
    if (len != S288_FBK_LEN || buf[0] != 0xFCu || buf[1] != 0xEEu) {
        return false;
    }
    /* S288 反馈 CRC32 覆盖 byte[2..21] 共 20 字节，校验值在 byte[22..25] */
    if (drv_s288_crc(buf + 2, 20u) != le32(buf + 22)) {
        return false;
    }

    if (fb) {
        fb->id         = buf[2] & 0x0Fu;
        fb->mode       = (buf[2] >> 4) & 0x07u;
        fb->timeout    = (buf[2] & 0x80u) != 0u;
        fb->temp       = (int8_t)buf[3];
        fb->sensor     = buf[4];
        fb->vol_raw    = buf[5];
        fb->torque_raw = (int16_t)((uint16_t)buf[6] | ((uint16_t)buf[7] << 8));
        fb->speed_raw  = (int16_t)((uint16_t)buf[8] | ((uint16_t)buf[9] << 8));
        fb->pos_raw    = (int32_t)le32(buf + 10);
        fb->error      = le32(buf + 14);
        uint16_t out   = (uint16_t)((uint16_t)buf[18] | ((uint16_t)buf[19] << 8));
        fb->out_pos    = out & 0x1FFFu;
        fb->warning    = (uint8_t)(out >> 13);
    }
    return true;
}

/**
 * @brief  在接收流中扫描匹配指定舵机 ID 的合法 S288 反馈帧。
 *         优先匹配完整 26B (0xFC 0xEE)；若半双工切换瞬间 0.7V 空闲电平导致首字节
 *         0xFC 丢失，则对 0xEE 起始的 25B 数据自动前补 0xFC 并做严格 CRC32 验真。
 * @param  rx          原始接收缓冲。
 * @param  rx_len      接收字节长度。
 * @param  expected_id 期望匹配的舵机 ID (0..14)。
 * @param  out_raw     可选输出：还原后的完整 26B 原始帧（不需要可传 NULL）。
 * @param  out_fb      可选输出：解析后的反馈结构（不需要可传 NULL）。
 * @return 找到并通过 CRC32 校验返回 true，否则返回 false。
 */
bool drv_s288_find_frame(const uint8_t *rx, uint16_t rx_len, uint8_t expected_id,
                         uint8_t out_raw[S288_FBK_LEN], s288_feedback_t *out_fb)
{
    uint8_t tmp[S288_FBK_LEN];

    for (uint16_t pos = 0u; pos < rx_len; ++pos) {
        if (rx[pos] == 0xFCu && (pos + S288_FBK_LEN) <= rx_len && rx[pos + 1u] == 0xEEu) {
            if ((rx[pos + 2u] & 0x0Fu) == expected_id &&
                drv_s288_parse(rx + pos, S288_FBK_LEN, out_fb)) {
                if (out_raw) {
                    for (uint16_t i = 0u; i < S288_FBK_LEN; ++i) {
                        out_raw[i] = rx[pos + i];
                    }
                }
                return true;
            }
        } else if (rx[pos] == 0xEEu && (pos + (S288_FBK_LEN - 1u)) <= rx_len) {
            /* 兼容首字节 0xFC 被硬件空闲态吞掉的 25B 回包，由 CRC32 保证零误判 */
            if ((rx[pos + 1u] & 0x0Fu) == expected_id) {
                tmp[0] = 0xFCu;
                for (uint16_t i = 0u; i < (S288_FBK_LEN - 1u); ++i) {
                    tmp[i + 1u] = rx[pos + i];
                }
                if (drv_s288_parse(tmp, S288_FBK_LEN, out_fb)) {
                    if (out_raw) {
                        for (uint16_t i = 0u; i < S288_FBK_LEN; ++i) {
                            out_raw[i] = tmp[i];
                        }
                    }
                    return true;
                }
            }
        }
    }
    return false;
}
