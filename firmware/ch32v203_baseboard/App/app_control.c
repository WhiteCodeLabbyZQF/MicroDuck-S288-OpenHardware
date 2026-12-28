/**
 * @file    app_control.c
 * @brief   底板控制核心实现：4 Mbps 多舵机批量同步、IMU 采样、500 ms 看门狗与 SWD 调试钩子
 * @author  white
 * @date    2026-12-28
 * @version v1.0.0
 */
#include "app_control.h"
#include "bsp_clock.h"
#include "bsp_tim.h"
#include "bsp_uart_servo.h"
#include "board_config.h"
#include "drv_icm42670p.h"
#include "ch32v20x.h"

/* ---- SWD 外部调试可读遥测邮箱与单舵机探测钩子 ----------------------------- */
/* 注：build.ps1 会通过 nm 导出这些符号地址至 build/microduck_v1.{mailbox,swd} */
volatile telemetry_t imu_mailbox;

volatile uint32_t swd_servo_request, swd_servo_result;
volatile uint8_t  swd_servo_reply[S288_FBK_LEN];
volatile uint8_t  swd_servo_raw[32];
volatile uint32_t swd_servo_rx_length, swd_servo_rx_faults, swd_servo_status;

#define SWD_MAGIC_FOC   (0x53455200UL)  /* "SER\0": mode=1 FOC 零增益查询 */
#define SWD_MAGIC_STOP  (0x53545000UL)  /* "STP\0": mode=0 Stop 查询 */

/* ---- 模块私有运行态 ------------------------------------------------------ */
static telemetry_t s_telemetry;          /* 内部遥测源数据 */
static bool        s_armed;              /* 解锁标志：false 时拦截一切带力矩/增益命令 */
static uint32_t    s_arm_since_us;       /* 最近一次解锁或有效同步帧的微秒时间戳 */
static uint32_t    s_last_imu_poll_us;   /* 上次轮询 IMU DRDY 的时间戳 */
static uint32_t    s_last_imu_sample_us; /* 上次成功读取 IMU 样本的时间戳 */
static uint32_t    s_last_imu_retry_us;  /* 上次重试初始化 IMU 的时间戳 */

static void swd_probe_poll(void);

/**
 * @brief  按小端序解码 4 字节为 32 位无符号整数。
 * @param  p 指向至少 4 字节的源缓冲区。
 * @return 解码得到的 32 位小端整数。
 */
static uint32_t le32(const uint8_t *p)
{
    return (uint32_t)p[0]
         | ((uint32_t)p[1] << 8)
         | ((uint32_t)p[2] << 16)
         | ((uint32_t)p[3] << 24);
}

/**
 * @brief  使用奇偶顺序锁将内部 s_telemetry 一致地发布到 SWD 全局邮箱 imu_mailbox。
 *         写入前先置 guard 为奇数，写完所有字并加内存屏障后再置 guard 为偶数，
 *         使外部 SWD 读到 guard==end_guard 且为偶数时可确保快照无撕裂。
 */
static void publish_telemetry(void)
{
    static uint32_t guard;
    guard += 2u;
    s_telemetry.guard     = guard;
    s_telemetry.end_guard = guard;
    s_telemetry.armed     = s_armed ? 1u : 0u;
    s_telemetry.clock_hz  = SystemCoreClock;

    imu_mailbox.guard = guard - 1u;
    __asm volatile ("" ::: "memory");
    const uint32_t    *src = (const uint32_t *)&s_telemetry;
    volatile uint32_t *out = (volatile uint32_t *)&imu_mailbox;
    for (unsigned i = 1u; i < sizeof(s_telemetry) / 4u; ++i) {
        out[i] = src[i];
    }
    __asm volatile ("" ::: "memory");
    imu_mailbox.guard = guard;
}

/**
 * @brief  若板载 ICM-42670-P 有新数据就绪，读取一组 6 轴+温度原始采样并刷新遥测。
 */
static void sample_imu_once(void)
{
    if (!drv_imu_ready()) {
        return;
    }
    imu_sample_t smp;
    if (!drv_imu_read(&smp)) {
        return;
    }
    uint32_t now = bsp_tim_us();
    s_telemetry.sample_us += (now - s_last_imu_sample_us);
    s_last_imu_sample_us   = now;
    s_telemetry.temp       = smp.temp;
    s_telemetry.ax         = smp.ax;
    s_telemetry.ay         = smp.ay;
    s_telemetry.az         = smp.az;
    s_telemetry.gx         = smp.gx;
    s_telemetry.gy         = smp.gy;
    s_telemetry.gz         = smp.gz;
    ++s_telemetry.sample;
    s_telemetry.flags     |= 4u;
    publish_telemetry();
}

/**
 * @brief  判断结构化舵机指令是否包含会使电机出力的 FOC 非零控制参数。
 * @param  mode   舵机模式 (0=Stop, 1=FOC)。
 * @param  torque 转子前馈力矩定点值。
 * @param  speed  转子目标速度定点值。
 * @param  kp     转子刚度定点值。
 * @param  kd     转子阻尼定点值。
 * @return 若为 FOC 且存在非零力矩/速度/增益返回 true，否则返回 false。
 */
static bool is_motion_fields(uint8_t mode, int16_t torque, int16_t speed, int16_t kp, int16_t kd)
{
    return (mode == S288_MODE_FOC) && (torque != 0 || speed != 0 || kp != 0 || kd != 0);
}

/**
 * @brief  判断原始 20 字节 S288 帧是否为可能产生力矩输出的运动控制帧。
 * @param  cmd 20 字节原生 S288 命令帧。
 * @return 若模式为 FOC 且负载字节 [4..15] 不全为 0 则返回 true。
 */
static bool is_motion_cmd_raw(const uint8_t *cmd)
{
    if (((cmd[2] >> 4) & 0x07u) != S288_MODE_FOC) {
        return false;
    }
    for (uint16_t i = 4u; i < 16u; ++i) {
        if (cmd[i] != 0u) {
            return true;
        }
    }
    return false;
}

/**
 * @brief  初始化底板控制核心：默认强制上锁、记录计时基准并写入初始遥测头。
 */
void app_control_init(void)
{
    SystemCoreClockUpdate();
    s_armed              = false;
    s_arm_since_us       = 0u;
    s_last_imu_poll_us   = bsp_tim_us();
    s_last_imu_sample_us = s_last_imu_poll_us;
    s_last_imu_retry_us  = s_last_imu_poll_us;

    s_telemetry.magic    = TELEMETRY_MAGIC;
    s_telemetry.version  = TELEMETRY_VERSION;
    s_telemetry.clock_hz = SystemCoreClock;
    s_telemetry.whoami   = drv_imu_whoami();
    s_telemetry.flags    = drv_imu_ready() ? 3u : 0u;
    publish_telemetry();
}

/**
 * @brief  非阻塞控制层周期任务（由 main 主循环高频调用）。
 *         负责：1) 解锁后 500 ms 失联自动上锁；2) 900 us 周期轮询 IMU 或 1 s 掉线重连；
 *         3) 响应 SWD 单舵机调试探测。
 */
void app_control_poll(void)
{
    /* 1. 解锁看门狗：上位机超过 ARM_TIMEOUT_US (500 ms) 无有效通信自动回退上锁 */
    if (s_armed && bsp_tim_elapsed(s_arm_since_us, ARM_TIMEOUT_US)) {
        s_armed = false;
        publish_telemetry();
    }

    /* 2. IMU 后台轮询：正常时每 900 us 检查 DRDY，异常时每 1 s 重试初始化 */
    if (drv_imu_ready()) {
        if (bsp_tim_elapsed(s_last_imu_poll_us, IMU_POLL_INTERVAL_US)) {
            s_last_imu_poll_us = bsp_tim_us();
            sample_imu_once();
        }
    } else if (bsp_tim_elapsed(s_last_imu_retry_us, IMU_RETRY_INTERVAL_US)) {
        s_last_imu_retry_us = bsp_tim_us();
        drv_imu_init();
        s_telemetry.whoami = drv_imu_whoami();
        if (drv_imu_ready()) {
            s_telemetry.flags |= 3u;
        }
        publish_telemetry();
    }

    /* 3. 处理 WCH-LinkE SWD 内存注入的单舵机探测命令 */
    swd_probe_poll();
}

/**
 * @brief  执行一轮多舵机 4 Mbps 批量同步收发并原子打包最新 IMU 采样。
 * @param  cmds      上位机下发的舵机指令数组（每项 14 字节）。
 * @param  count     指令数量，上限钳位至 PROTO_MAX_SERVOS (15)。
 * @param  cmd_flags 帧控制标志（bit0 为 PROTO_CMD_FLAG_TIMEOUT 舵机 1 s 超时保护）。
 * @param  out_imu   输出：同步结束后立即刷新的 20 字节 IMU 状态头与在线位图。
 * @param  out_fbs   输出：与 cmds 顺序一一对应的 14 字节舵机反馈数组。
 * @return 本轮 CRC32 校验通过的舵机在线掩码 (bit[id]=1)。
 */
uint16_t app_control_sync_exchange(const proto_servo_cmd_t *cmds, uint8_t count, uint8_t cmd_flags,
                                   proto_imu_header_t *out_imu, proto_servo_fb_t *out_fbs)
{
    bsp_clock_ensure_hse();

    if (count > PROTO_MAX_SERVOS) {
        count = PROTO_MAX_SERVOS;
    }

    /* 上位机有效同步帧到达，喂解锁看门狗 */
    if (s_armed) {
        s_arm_since_us = bsp_tim_us();
    }

    bool     use_timeout = (cmd_flags & PROTO_CMD_FLAG_TIMEOUT) != 0u;
    uint16_t online_mask = 0u;
    uint8_t  tx[S288_CMD_LEN];
    uint8_t  rx[40];

    for (uint8_t i = 0u; i < count; ++i) {
        const proto_servo_cmd_t *c = &cmds[i];
        proto_servo_fb_t        *f = &out_fbs[i];

        /* 先清零该槽位反馈，未收到合法回包时 status.valid=0 */
        f->id           = c->id;
        f->status       = 0u;
        f->case_temp_c  = 0;
        f->vol_raw      = 0u;
        f->torque_raw   = 0;
        f->speed_raw    = 0;
        f->pos_raw      = 0;
        f->out_pos_warn = 0u;

        if (c->id >= PROTO_MAX_SERVOS || c->mode > S288_MODE_FOC) {
            ++s_telemetry.errors;
            continue;
        }

        /* 硬件级安全锁：未解锁时强制将任意非零力矩/增益命令降级为零力矩查询 */
        int16_t torque = c->torque_raw;
        int16_t speed  = c->speed_raw;
        int32_t pos    = c->pos_raw;
        int16_t kp     = c->kp_raw;
        int16_t kd     = c->kd_raw;
        uint8_t mode   = c->mode;
        bool    tmo    = use_timeout;

        if (!s_armed && is_motion_fields(mode, torque, speed, kp, kd)) {
            torque = 0;
            speed  = 0;
            pos    = 0;
            kp     = 0;
            kd     = 0;
            tmo    = false;
        }

        drv_s288_pack(tx, c->id, mode, tmo, torque, speed, pos, kp, kd);
        ++s_telemetry.requests;

        uint16_t        n = bsp_servo_exchange(tx, S288_CMD_LEN, rx, sizeof(rx), SERVO_RX_TIMEOUT_US);
        s288_feedback_t fb;
        if (drv_s288_find_frame(rx, n, c->id, 0, &fb)) {
            ++s_telemetry.replies;
            online_mask |= (uint16_t)(1u << c->id);

            uint8_t st = (uint8_t)((fb.mode & 0x07u)
                                   | (fb.timeout ? 0x08u : 0x00u)
                                   | PROTO_FB_FLAG_VALID);
            if (fb.error != 0u) {
                st |= PROTO_FB_FLAG_ERROR;
            }
            if (fb.warning != 0u) {
                st |= PROTO_FB_FLAG_WARNING;
            }
            f->status       = st;
            f->case_temp_c  = fb.temp;
            f->vol_raw      = fb.vol_raw;
            f->torque_raw   = fb.torque_raw;
            f->speed_raw    = fb.speed_raw;
            f->pos_raw      = fb.pos_raw;
            f->out_pos_warn = (uint16_t)((fb.out_pos & 0x1FFFu) | ((uint16_t)(fb.warning & 0x07u) << 13));
        } else {
            ++s_telemetry.errors;
        }
    }

    /* 批量舵机轮询结束后再抓一次最新 IMU 样本，保证同帧 IMU 与舵机时间对齐 */
    sample_imu_once();

    out_imu->timestamp_us = bsp_tim_us();
    out_imu->ax           = (int16_t)s_telemetry.ax;
    out_imu->ay           = (int16_t)s_telemetry.ay;
    out_imu->az           = (int16_t)s_telemetry.az;
    out_imu->gx           = (int16_t)s_telemetry.gx;
    out_imu->gy           = (int16_t)s_telemetry.gy;
    out_imu->gz           = (int16_t)s_telemetry.gz;
    out_imu->temp_raw     = (int16_t)s_telemetry.temp;
    out_imu->online_mask  = online_mask;

    publish_telemetry();
    return online_mask;
}

/**
 * @brief  向后兼容的单帧 20 字节原生 S288 命令透传（校验 CRC32 与安全锁后转发）。
 * @param  cmd   输入 20 字节原生 S288 命令帧。
 * @param  reply 输出 26 字节原生 S288 反馈帧缓冲。
 * @return 收到合法回包返回 26 (S288_FBK_LEN)，否则返回 0（运动帧失败自动上锁）。
 */
uint16_t app_control_servo_forward(const uint8_t *cmd, uint8_t *reply)
{
    bsp_clock_ensure_hse();

    uint8_t id      = cmd[2] & 0x0Fu;
    uint8_t mode    = (cmd[2] >> 4) & 0x07u;
    bool    timeout = (cmd[2] & 0x80u) != 0u;
    bool    motion  = is_motion_cmd_raw(cmd);

    /* 拦截坏 CRC、非法 ID/模式、或未解锁/未开超时标志的运动帧 */
    if (drv_s288_crc(cmd, 16u) != le32(cmd + 16) || id >= PROTO_MAX_SERVOS ||
        mode > S288_MODE_FOC || cmd[3] != 0u || (motion && (!s_armed || !timeout))) {
        ++s_telemetry.errors;
        publish_telemetry();
        return 0u;
    }

    ++s_telemetry.requests;
    uint8_t  rx[40];
    uint16_t n     = bsp_servo_exchange(cmd, S288_CMD_LEN, rx, sizeof(rx), SERVO_RX_TIMEOUT_US);
    bool     valid = drv_s288_find_frame(rx, n, id, reply, 0);

    if (valid) {
        if (motion) {
            s_arm_since_us = bsp_tim_us();
        }
        ++s_telemetry.replies;
    } else {
        ++s_telemetry.errors;
        if (motion) {
            s_armed = false;
        }
    }
    publish_telemetry();
    return valid ? S288_FBK_LEN : 0u;
}

/**
 * @brief  设置底板解锁使能标志；解锁时立即重置 500 ms 看门狗起点。
 * @param  armed true=解锁允许力矩输出，false=立即上锁。
 */
void app_control_set_armed(bool armed)
{
    s_armed = armed;
    if (armed) {
        s_arm_since_us = bsp_tim_us();
    }
    publish_telemetry();
}

/**
 * @brief  查询底板当前解锁状态。
 * @return true 表示已解锁，false 表示已上锁。
 */
bool app_control_is_armed(void)
{
    return s_armed;
}

/**
 * @brief  组装当前协议状态标志位图 (ARMED | IMU_READY | HSE_OK)。
 * @return 8 位状态掩码。
 */
uint8_t app_control_status_flags(void)
{
    uint8_t f = 0u;
    if (s_armed) {
        f |= PROTO_STATUS_ARMED;
    }
    if (drv_imu_ready()) {
        f |= PROTO_STATUS_IMU_READY;
    }
    if (bsp_clock_is_hse_locked()) {
        f |= PROTO_STATUS_HSE_OK;
    }
    return f;
}

/**
 * @brief  填充 PING_INFO 应答结构体，同时触发一次 HSE 时钟锁定检查。
 * @param  out 输出结构体指针。
 */
void app_control_fill_ping(proto_ping_payload_t *out)
{
    bsp_clock_ensure_hse();
    out->fw_version   = FW_VERSION_U16;
    out->imu_whoami   = drv_imu_whoami();
    out->status_flags = app_control_status_flags();
    out->clock_hz     = SystemCoreClock;
    out->requests     = s_telemetry.requests;
    out->replies      = s_telemetry.replies;
    out->errors       = s_telemetry.errors;
}

/**
 * @brief  获取内部遥测快照只读指针（供串口文本命令 IMU? / IMU+ 使用）。
 * @return 指向 s_telemetry 的常量指针。
 */
const telemetry_t *app_control_telemetry(void)
{
    return &s_telemetry;
}

/**
 * @brief  处理通过 WCH-LinkE SWD 写入 swd_servo_request 的单舵机离线探测请求。
 *         仅在底板处于上锁态时允许执行，结果状态码写入 swd_servo_result：
 *         2=成功解析回包, 3=超时或CRC失败, 4=非法参数或处于解锁态拒绝执行。
 */
static void swd_probe_poll(void)
{
    uint32_t request = swd_servo_request;
    if (!request) {
        return;
    }
    swd_servo_request = 0u;

    uint8_t  id  = (uint8_t)(request & 0x0Fu);
    uint32_t tag = request & ~0x0FUL;
    if ((tag != SWD_MAGIC_FOC && tag != SWD_MAGIC_STOP) || id >= PROTO_MAX_SERVOS || s_armed) {
        swd_servo_result = 4u;
        return;
    }

    bsp_clock_ensure_hse();

    uint8_t cmd[S288_CMD_LEN];
    if (tag == SWD_MAGIC_STOP) {
        drv_s288_pack(cmd, id, S288_MODE_LOCK, true, 0, 0, 0, 0, 0);
    } else {
        drv_s288_pack(cmd, id, S288_MODE_FOC, false, 0, 0, 0, 0, 0);
    }

    uint8_t  rx[40];
    uint16_t n = bsp_servo_exchange(cmd, S288_CMD_LEN, rx, sizeof(rx), SERVO_SWD_TIMEOUT_US);

    swd_servo_rx_length = n;
    swd_servo_rx_faults = bsp_servo_last_faults();
    swd_servo_status    = bsp_servo_last_status();
    for (uint16_t i = 0u; i < n && i < sizeof(swd_servo_raw); ++i) {
        swd_servo_raw[i] = rx[i];
    }

    uint8_t matched[S288_FBK_LEN];
    bool    valid = drv_s288_find_frame(rx, n, id, matched, 0);
    if (valid) {
        for (uint16_t i = 0u; i < S288_FBK_LEN; ++i) {
            swd_servo_reply[i] = matched[i];
        }
        ++s_telemetry.replies;
    } else {
        ++s_telemetry.errors;
    }
    ++s_telemetry.requests;
    swd_servo_result = valid ? 2u : 3u;
    publish_telemetry();
}
