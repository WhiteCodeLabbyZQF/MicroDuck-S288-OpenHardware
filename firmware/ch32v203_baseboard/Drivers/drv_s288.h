/**
 * @file    drv_s288.h
 * @brief   S288 20 字节命令、26 字节反馈协议编解码与 CRC32
 * @author  white
 * @date    2026-12-28
 * @version v1.0.0
 */
#ifndef __DRV_S288_H
#define __DRV_S288_H

#include <stdint.h>
#include <stdbool.h>

#ifdef __cplusplus
extern "C" {
#endif

#define S288_CMD_LEN   (20u)
#define S288_FBK_LEN   (26u)

#define S288_MODE_LOCK (0u)   /* Stop / 锁定 */
#define S288_MODE_FOC  (1u)   /* FOC 闭环 */

typedef struct {
    uint8_t  id;
    uint8_t  mode;
    bool     timeout;
    int8_t   temp;        /* 壳体温度 °C */
    uint8_t  sensor;      /* 绕组温度 °C */
    uint8_t  vol_raw;     /* 端电压 raw (V = vol_raw / 2.0) */
    int16_t  torque_raw;  /* 转子扭矩 (256000 = 1 N·m) */
    int16_t  speed_raw;   /* 转子速度 (2.56/2pi = 1 rad/s) */
    int32_t  pos_raw;     /* 转子位置 (32768/2pi = 1 rad) */
    uint32_t error;       /* 故障码 */
    uint16_t out_pos;     /* 13-bit 输出端绝对编码器 */
    uint8_t  warning;     /* 3-bit 警告码 */
} s288_feedback_t;

uint32_t drv_s288_crc(const uint8_t *data, uint16_t len);

void drv_s288_pack(uint8_t cmd[S288_CMD_LEN], uint8_t id, uint8_t mode, bool timeout,
                   int16_t torque, int16_t speed, int32_t pos, int16_t kp, int16_t kd);

bool drv_s288_parse(const uint8_t *buf, uint16_t len, s288_feedback_t *fb);

/**
 * @brief  在接收缓冲区中搜索并校验指定 ID 的完整 26 字节回包。
 *         支持完整 FC EE (26B) 以及 0.7V 空闲吞掉起始位时的 EE (25B，通过 CRC32 校验还原 0xFC)。
 */
bool drv_s288_find_frame(const uint8_t *rx, uint16_t rx_len, uint8_t expected_id,
                         uint8_t out_raw[S288_FBK_LEN], s288_feedback_t *out_fb);

#ifdef __cplusplus
}
#endif

#endif /* __DRV_S288_H */
