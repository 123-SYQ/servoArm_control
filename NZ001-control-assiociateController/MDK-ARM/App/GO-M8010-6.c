#include "GO-M8010-6.h"
#include "rs485_bus_tx.h"
#include <math.h>
#include <stdio.h>

#ifndef M_PI
#define M_PI 3.14159265358979323846
#endif

// 最近一次下发的 status 记录（按 ID 缓存 0..15）
static volatile uint8_t s_last_status[16]       = {0};
static volatile uint8_t s_last_status_valid[16] = {0};


/* ==================== 位置缓存 & 小端读取工具 ==================== */

#define M8010_MAX_ID   16u

/* 最近一次接收到的电机位置（Q15，多圈）以及状态位 */
static volatile int16_t s_torque_q8[M8010_MAX_ID];
static volatile int16_t s_speed_q8[M8010_MAX_ID];
static volatile int32_t s_pos_q15[M8010_MAX_ID];
static volatile uint8_t s_pos_valid[M8010_MAX_ID];
static volatile uint8_t s_status_bits[M8010_MAX_ID];
static volatile int8_t  s_temp_c[M8010_MAX_ID];
static volatile uint8_t s_error_bits[M8010_MAX_ID];
static volatile uint16_t s_force_raw[M8010_MAX_ID];
static volatile uint32_t s_tick_ms[M8010_MAX_ID];

/* 小端读取工具 */
static uint16_t rd16_le(const uint8_t *p)
{
    return (uint16_t)p[0] | ((uint16_t)p[1] << 8);
}
static int16_t rd16s_le(const uint8_t *p)
{
    return (int16_t)rd16_le(p);
}
static int32_t rd32s_le(const uint8_t *p)
{
    uint32_t v =  (uint32_t)p[0]
                | ((uint32_t)p[1] << 8)
                | ((uint32_t)p[2] << 16)
                | ((uint32_t)p[3] << 24);
    return (int32_t)v;
}

/* =========================== CRC 计算 =========================== */

static uint16_t kermit_update(uint16_t crc, uint8_t data)
{
    data ^= (uint8_t)(crc & 0xFFu);
    data ^= (uint8_t)(data << 4);
    return (uint16_t)((((uint16_t)data << 8) | (crc >> 8))
                      ^ (uint8_t)(data >> 4)
                      ^ ((uint16_t)data << 3));
}

// ==== KERMIT/CCITT CRC16（init=0x0000, refin/refout, poly=0x1021, LSB 优先）====
uint16_t crc16_kermit_u16(const uint8_t* data, uint16_t len)
{
    uint16_t crc = 0x0000;
    for (uint16_t i=0; i<len; ++i) {
        crc ^= data[i];
        for (uint8_t b=0; b<8; ++b) {
            if (crc & 0x0001) crc = (crc >> 1) ^ 0x8408;  // 0x8408 = bit-reflected 0x1021
            else              crc = (crc >> 1);
        }
    }
    return crc;
}

/* 命令帧 CRC：校验前15字节(KERMIT, init=0x0000)，小端 */
static uint16_t crc_cmd15(const uint8_t *p){
    uint16_t c=0;
    for (int i=0;i<15;i++) c = kermit_update(c, p[i]);
    return c;
}


// FE EE 11 : mode(1) + τ(2) + ω(2) + θ(4) + Kp(2) + Kd(2) + CRC(2)
#define M8010_GAIN_Q_MAX 32767L

static inline long sat_l(long v,long lo,long hi){
    if(v<lo) return lo;
    if(v>hi) return hi;
    return v;
}


/* =========================== 典型指令 =========================== */

void MotorCmd_PackAndMaybeSend(uint8_t id, uint8_t status,
                               float T_Nm, float W_mech_rad_s, float Pos_rad_rotor,
                               float Kp, float Kw)
{
    uint8_t tx[17] = {0};
    tx[0]=0xFE; tx[1]=0xEE;
    tx[2] = (uint8_t)(((status & 0x07) << 4) | (id & 0x0F));     // [高3bit]=STATUS, [低4bit]=ID

    // τ_set: Q8 (Nm*256), 有符号16位
    long tq = lroundf(T_Nm * 256.0f);
    tq = sat_l(tq, -32768, 32767);
    tx[3] = (uint8_t)(tq & 0xFF);
    tx[4] = (uint8_t)((tq>>8)&0xFF);

    // ω_set: (ω/2π)*256, 有符号16位（机械角速度 → 电机协议 Q8）
    long wq = lroundf((W_mech_rad_s / (2.0f*M_PI)) * 256.0f);
    wq = sat_l(wq, -32768, 32767);
    tx[5] = (uint8_t)(wq & 0xFF);
    tx[6] = (uint8_t)((wq>>8)&0xFF);

    // θ_set: (θ/2π)*32768, 有符号32位（多圈位置 Q15）
    long pq = lroundf((Pos_rad_rotor / (2.0f*M_PI)) * 32768.0f);
    if (pq < (long)INT32_MIN) pq = INT32_MIN;
    if (pq > (long)INT32_MAX) pq = INT32_MAX;
    tx[7]  = (uint8_t)(pq & 0xFF);
    tx[8]  = (uint8_t)((pq>>8)  & 0xFF);
    tx[9]  = (uint8_t)((pq>>16) & 0xFF);
    tx[10] = (uint8_t)((pq>>24) & 0xFF);

    // Kpos = Kp*1280, 无符号16位
    long kpq = lroundf(Kp * 1280.0f);
    kpq = sat_l(kpq, 0, M8010_GAIN_Q_MAX);
    tx[11] = (uint8_t)(kpq & 0xFF);
    tx[12] = (uint8_t)((kpq>>8)&0xFF);

    // Kspd = Kw*1280, 无符号16位
    long kwq = lroundf(Kw * 1280.0f);
    kwq = sat_l(kwq, 0, M8010_GAIN_Q_MAX);
    tx[13] = (uint8_t)(kwq & 0xFF);
    tx[14] = (uint8_t)((kwq>>8)&0xFF);

    // CRC(KERMIT/CCITT, init=0x0000)，校验前15字节，小端存储
		uint16_t crc = crc16_kermit_u16(tx, 15);
    (void)crc_cmd15; // 保留备用，避免未使用警告
    tx[15] = (uint8_t)(crc & 0xFF);
    tx[16] = (uint8_t)(crc >> 8);

    // 记录最近一次下发的 status（按 ID 缓存，用于 MotorCmd_IsFOCMode 查询）
    uint8_t idx = (uint8_t)(id & 0x0F);
    if (idx < 16) {
        s_last_status[idx]       = (status & 0x07);
        s_last_status_valid[idx] = 1u;
    }

    RS485_TxBytes(tx, 17);
}

// === 语义化控制封装 ===

void motor_safe_idle(uint8_t id)
{
    // status=0: 锁定/关断，所有控制量清零
    MotorCmd_PackAndMaybeSend(id, (uint8_t)M8010_STATUS_LOCK,
                              0.0f, 0.0f, 0.0f,
                              0.0f, 0.0f);
}

void motor_hold_here_soft(uint8_t id)
{
    float here;
    if (MotorRx_GetLastPosRad(id, &here)){
        // 使用当前位置作目标，给一个较小的 Kp 做“软保持”，status=1 → FOC 模式
        MotorCmd_PackAndMaybeSend(id, (uint8_t)M8010_STATUS_FOC,
                                  0.0f, 0.0f,
                                  here,        // 这里假定 sniff 返回的是转子侧角度
                                  0.010f, 0.0f);
    }else{
        // 没有位置信息时，仍然进入 FOC 模式，但不给位置/速度控制量
        MotorCmd_PackAndMaybeSend(id, (uint8_t)M8010_STATUS_FOC,
                                  0.0f, 0.0f,
                                  0.0f,
                                  0.0f, 0.0f);
    }
}

#ifndef MOTOR_POLE_PAIRS
#define MOTOR_POLE_PAIRS 7
#endif

void motor_spin_soft(uint8_t id, float mech_rpm, float kd)
{
    // mech_rpm 为输出轴机械转速；内部换算为机械角速度再按极对数变换为电角速度
    float mech_rad_s = mech_rpm * (2.0f*(float)M_PI) / 60.0f;
    float elec_rad_s = mech_rad_s * MOTOR_POLE_PAIRS;
    MotorCmd_PackAndMaybeSend(id, (uint8_t)M8010_STATUS_FOC,
                              0.0f,
                              elec_rad_s,
                              0.0f,
                              0.0f,
                              kd);
}

void motor_estop_soft(uint8_t id)
{
    // status=0 + 所有控制量清零，相当于“软急停”
    MotorCmd_PackAndMaybeSend(id, (uint8_t)M8010_STATUS_LOCK,
                              0.0f, 0.0f, 0.0f,
                              0.0f, 0.0f);
}


/* ==================== GO-M8010 回包解析 ==================== */
/* 由 sniff_rs485.c 调用，f 指向 0xFD 0xEE 帧头 */
void RS485_OnM8010Frame(const uint8_t *f, uint16_t n)
{
    if (f == NULL || n < 16u) {
        return;
    }

    /* 帧头 */
    if (!(f[0] == 0xFD && f[1] == 0xEE)) {
        return;
    }

    /* CRC 校验：前 14 字节为有效载荷 */
    uint16_t crc_calc = 0;
    for (int i = 0; i < 14; ++i) {
        crc_calc = kermit_update(crc_calc, f[i]);
    }
    uint16_t crc_rx = rd16_le(&f[14]);
    if (crc_calc != crc_rx) {
        return;
    }

    /* 字段解析 */
    uint8_t mode = f[2];
    uint8_t id   = (uint8_t)(mode & 0x0Fu);      /* 低 4 位为 ID (0..15) */
    if (id >= M8010_MAX_ID) {
        return;
    }

    int16_t tq_q8   = rd16s_le(&f[3]);           /* 转矩 Q8 */
    int16_t w_q8    = rd16s_le(&f[5]);           /* 角速度 Q8 */
    int32_t p_q15   = rd32s_le(&f[7]);           /* 位置 Q15 */
    int8_t  temp_c  = (int8_t)f[11];             /* 温度 -50..127 degC */
    uint16_t err_force = rd16_le(&f[12]);         /* bit0..2=错误码，bit3..14=force */

    s_torque_q8[id]    = tq_q8;
    s_speed_q8[id]     = w_q8;
    s_pos_q15[id]     = p_q15;
    s_pos_valid[id]   = 1u;
    s_status_bits[id] = (uint8_t)((mode >> 4) & 0x07u);  /* 高 3 位作为“状态码” */
    s_temp_c[id]      = temp_c;
    s_error_bits[id]  = (uint8_t)(err_force & 0x0007u);
    s_force_raw[id]   = (uint16_t)((err_force >> 3) & 0x0FFFu);
    s_tick_ms[id]     = HAL_GetTick();

#if GO_M8010_DEBUG_RX
    const float two_pi = 2.0f * (float)M_PI;
    float tau     = (float)tq_q8 / 256.0f;
    float omg     = (float)w_q8  / 256.0f * two_pi;
    float pos_rad = (float)p_q15 / 32768.0f * two_pi;
    DBG_UART_Printf("[RX16] id=%u tau=%.3fNm w=%.3frad/s pos=%.3frad temp=%d err=%u force=%u\r\n",
                    (unsigned)id, tau, omg, pos_rad,
                    (int)temp_c,
                    (unsigned)s_error_bits[id],
                    (unsigned)s_force_raw[id]);
#endif
}

/* 最近一次接收到的位置（多圈，rad） */
uint8_t MotorRx_GetLastPosRad(uint8_t id, float *out_pos)
{
    if (out_pos == NULL || id >= M8010_MAX_ID || !s_pos_valid[id]) {
        return 0u;
    }
    const float two_pi = 2.0f * (float)M_PI;
    *out_pos = (float)s_pos_q15[id] / 32768.0f * two_pi;
    return 1u;
}

uint8_t M8010_GetLastStatus(uint8_t id, M8010_Status_t *out)
{
    if (out == NULL || id >= M8010_MAX_ID || !s_pos_valid[id]) {
        return 0u;
    }

    out->valid     = 1u;
    out->id        = id;
    out->status    = s_status_bits[id];
    out->temp_c    = s_temp_c[id];
    out->error     = s_error_bits[id];
    out->force_raw = s_force_raw[id];
    out->torque_q8 = s_torque_q8[id];
    out->speed_q8  = s_speed_q8[id];
    out->pos_q15   = s_pos_q15[id];
    out->tick_ms   = s_tick_ms[id];
    return 1u;
}

/* 查询当前是否处于“FOC 闭环运行模式”（status = 1）
 * 注意：仅在至少收到过一帧该电机的应答后才可能返回 1。
 */
uint8_t MotorCmd_IsFOCMode(uint8_t id)
{
    if (id >= M8010_MAX_ID || !s_pos_valid[id]) {
        return 0u;
    }
    return (s_status_bits[id] == 1u) ? 1u : 0u;
}

uint8_t MotorRx_GetLastTickMs(uint8_t id, uint32_t *out_tick_ms)
{
    if (out_tick_ms == NULL || id >= M8010_MAX_ID || !s_pos_valid[id]) {
        return 0u;
    }
    *out_tick_ms = s_tick_ms[id];
    return 1u;
}
