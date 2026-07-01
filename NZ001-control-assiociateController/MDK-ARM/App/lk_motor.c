#include "lk_motor.h"
#include "rs485_bus_tx.h"
#include <string.h>
#include <stdio.h>
#include "stm32f1xx_hal.h"

#define LK_ID_MIN    0x01u
#define LK_ID_MAX    0x20u
#define LK_MAX_DATA_LEN   16u

#define LK_IQ_LSB_MF_A   (33.0f / 4096.0f)
#define LK_IQ_LSB_MG_A   (66.0f / 4096.0f)

typedef struct {
    uint8_t  valid;
    uint8_t  cmd;
    int8_t   temp;
    int16_t  power_or_torque;
    int16_t  speed;
    uint16_t encoder;
    uint32_t tick_ms;

    uint8_t  status1_valid;
    uint8_t  error_state;
    uint8_t  motor_state;
    int16_t  bus_voltage_raw;
    int16_t  bus_current_raw;
    uint32_t status1_tick_ms;
} LK_State_t;

static volatile LK_State_t s_lk_state[0x21];

static LkMotorModel_t lk_model_for_bus_id(uint8_t id)
{
    switch (id) {
    case 6u:
        return LK_MODEL_MF;
    case 1u:
        return LK_MODEL_MHF;
    case 2u:
    case 3u:
        return LK_MODEL_MS;
    default:
        return LK_MODEL_UNKNOWN;
    }
}

uint32_t LK_EncoderCountsPerRev(uint8_t id)
{
    if (lk_model_for_bus_id(id) == LK_MODEL_MS) {
        return (uint32_t)LK_ENCODER_COUNTS_PER_REV_MS;
    }
    return (uint32_t)LK_ENCODER_COUNTS_PER_REV_DEFAULT;
}

float LK_EncoderToDeg(uint8_t id, uint16_t enc)
{
    uint32_t cpr = LK_EncoderCountsPerRev(id);
    if (cpr == 0u) {
        return (float)enc / 100.0f;
    }
    return ((float)(enc % cpr) * 360.0f) / (float)cpr;
}

static uint16_t lk_encoder_to_deg_x100(uint8_t id, uint16_t enc)
{
    float deg = LK_EncoderToDeg(id, enc);
    uint32_t x = (uint32_t)(deg * 100.0f + 0.5f);
    if (x >= 36000u) {
        x -= 36000u;
    }
    return (uint16_t)x;
}

static int32_t lk_wrap_diff_deg_x100(int32_t diff)
{
    while (diff > 18000) {
        diff -= 36000;
    }
    while (diff < -18000) {
        diff += 36000;
    }
    return diff;
}

static int32_t lk_normalize_deg_signed_x100(int32_t a)
{
    while (a >= 36000) {
        a -= 36000;
    }
    while (a <= -36000) {
        a += 36000;
    }
    if (a > 18000) {
        a -= 36000;
    }
    if (a < -18000) {
        a += 36000;
    }
    return a;
}

static void lk_copy_state_to_out(const LK_State_t *st, LK_Status_t *out)
{
    out->valid            = st->valid;
    out->temp             = st->temp;
    out->power_or_torque  = st->power_or_torque;
    out->speed            = st->speed;
    out->encoder          = st->encoder;
    out->tick_ms          = st->tick_ms;
    out->status1_valid    = st->status1_valid;
    out->error_state      = st->error_state;
    out->motor_state      = st->motor_state;
    out->bus_voltage_raw  = st->bus_voltage_raw;
    out->bus_current_raw  = st->bus_current_raw;
    out->status1_tick_ms  = st->status1_tick_ms;
}

static uint8_t lk_pack_frame(uint8_t *buf,
                             uint8_t  cmd,
                             uint8_t  id,
                             uint8_t  size,
                             const uint8_t *data)
{
    if (!buf) {
        return 0u;
    }
    if (id < LK_ID_MIN || id > LK_ID_MAX) {
        return 0u;
    }
    if (size > LK_MAX_DATA_LEN) {
        return 0u;
    }

    buf[0] = LK_CMD_HEAD;
    buf[1] = cmd;
    buf[2] = id;
    buf[3] = size;

    uint8_t sum = 0u;
    for (int i = 0; i < 4; ++i) {
        sum = (uint8_t)(sum + buf[i]);
    }
    buf[4] = sum;

    uint8_t total = 5u;
    if (size > 0u) {
        uint8_t dsum = 0u;
        for (uint8_t i = 0u; i < size; ++i) {
            uint8_t v = data ? data[i] : 0u;
            buf[5u + i] = v;
            dsum = (uint8_t)(dsum + v);
        }
        buf[5u + size] = dsum;
        total = (uint8_t)(5u + size + 1u);
    }
    return total;
}

static void lk_send_cmd(uint8_t cmd, uint8_t id, uint8_t size, const uint8_t *data)
{
    uint8_t buf[5u + LK_MAX_DATA_LEN + 1u];
    uint8_t len = lk_pack_frame(buf, cmd, id, size, data);
    if (len == 0u) {
        return;
    }
    RS485_TxBytes(buf, len);
}

void LK_SendReadStatus1(uint8_t id)
{
    lk_send_cmd(LK_CMD_READ_STATUS1, id, 0u, NULL);
}

void LK_SendReadStatus2(uint8_t id)
{
    lk_send_cmd(LK_CMD_READ_STATUS2, id, 0u, NULL);
}

void LK_SendClearError(uint8_t id)
{
    lk_send_cmd(LK_CMD_CLEAR_ERRFLAG, id, 0u, NULL);
}

void LK_SendClearTurns(uint8_t id)
{
    lk_send_cmd(LK_CMD_CLEAR_TURNS, id, 0u, NULL);
}

void LK_SendStop(uint8_t id)
{
    lk_send_cmd(LK_CMD_STOP, id, 0u, NULL);
}

void LK_SendOpenControl(uint8_t id, int16_t powerControl)
{
    uint8_t data[2];
    uint16_t v = (uint16_t)powerControl;
    data[0] = (uint8_t)(v & 0xFFu);
    data[1] = (uint8_t)((v >> 8) & 0xFFu);
    lk_send_cmd(LK_CMD_OPEN_CONTROL, id, 2u, data);
}

void LK_SendSpeedControl(uint8_t id, int32_t speed_dps_x100)
{
    uint8_t data[4];
    uint32_t v = (uint32_t)speed_dps_x100;
    data[0] = (uint8_t)(v & 0xFFu);
    data[1] = (uint8_t)((v >> 8) & 0xFFu);
    data[2] = (uint8_t)((v >> 16) & 0xFFu);
    data[3] = (uint8_t)((v >> 24) & 0xFFu);
    lk_send_cmd(LK_CMD_SPEED_CONTROL, id, 4u, data);
}

void LK_SendTorqueControl(uint8_t id, int16_t iqControl)
{
    uint8_t data[2];
    uint16_t v = (uint16_t)iqControl;
    data[0] = (uint8_t)(v & 0xFFu);
    data[1] = (uint8_t)((v >> 8) & 0xFFu);
    lk_send_cmd(LK_CMD_TORQUE_CONTROL, id, 2u, data);
}

void LK_SendSingleTurnPos1(uint8_t id, uint8_t spinDir, uint16_t angle_deg_x100)
{
    uint8_t data[4];
    data[0] = spinDir;
    data[1] = (uint8_t)(angle_deg_x100 & 0xFFu);
    data[2] = (uint8_t)((angle_deg_x100 >> 8) & 0xFFu);
    data[3] = 0x00u;
    lk_send_cmd(LK_CMD_POS_SINGLE_1, id, 4u, data);
}

void LK_SendSingleTurnPos2(uint8_t id,
                           uint8_t spinDir,
                           uint16_t angle_deg_x100,
                           uint32_t maxSpeed_dps_x100)
{
    uint8_t data[8];
    data[0] = spinDir;
    data[1] = (uint8_t)(angle_deg_x100 & 0xFFu);
    data[2] = (uint8_t)((angle_deg_x100 >> 8) & 0xFFu);
    data[3] = 0x00u;
    data[4] = (uint8_t)(maxSpeed_dps_x100 & 0xFFu);
    data[5] = (uint8_t)((maxSpeed_dps_x100 >> 8) & 0xFFu);
    data[6] = (uint8_t)((maxSpeed_dps_x100 >> 16) & 0xFFu);
    data[7] = (uint8_t)((maxSpeed_dps_x100 >> 24) & 0xFFu);
    lk_send_cmd(LK_CMD_POS_SINGLE_2, id, 8u, data);
}

LkMotorModel_t LK_ModelForBusId(uint8_t id)
{
    return lk_model_for_bus_id(id);
}

float LK_IqAmps(uint8_t id, int16_t iq_raw)
{
    LkMotorModel_t model = lk_model_for_bus_id(id);
    float lsb = LK_IQ_LSB_MF_A;
    if (model == LK_MODEL_MG) {
        lsb = LK_IQ_LSB_MG_A;
    }
    return (float)iq_raw * lsb;
}

float LK_OutputPower(uint8_t id, int16_t power_raw)
{
    (void)id;
    return (float)power_raw;
}

float LK_BusVoltageV(const LK_Status_t *st)
{
    if (st == NULL) {
        return 0.0f;
    }
    return (float)st->bus_voltage_raw * 0.01f;
}

float LK_BusCurrentA(const LK_Status_t *st)
{
    if (st == NULL) {
        return 0.0f;
    }
    return (float)st->bus_current_raw * 0.01f;
}

float LK_ReportTorqueOrPower(uint8_t id, const LK_Status_t *st)
{
    if (st == NULL) {
        return 0.0f;
    }
    if (lk_model_for_bus_id(id) == LK_MODEL_MS) {
        return LK_OutputPower(id, st->power_or_torque);
    }
    return LK_IqAmps(id, st->power_or_torque);
}

uint8_t LK_HasFault(const LK_Status_t *st)
{
    if (st == NULL) {
        return 0u;
    }
    return (st->status1_valid != 0u && st->error_state != 0u) ? 1u : 0u;
}

uint16_t LK_FaultCode(const LK_Status_t *st)
{
    if (st == NULL) {
        return 0u;
    }
    return (uint16_t)st->error_state;
}

uint8_t LK_Status1NeedsPoll(uint8_t id, uint32_t now_ms)
{
    LK_State_t st;

    if (id == 0u || id > 0x20u) {
        return 0u;
    }

    __disable_irq();
    st = s_lk_state[id];
    __enable_irq();

    if (st.status1_valid == 0u) {
        return 1u;
    }
    if (st.status1_tick_ms > now_ms) {
        return 1u;
    }
    return ((now_ms - st.status1_tick_ms) >= (uint32_t)LK_STATUS1_POLL_MS) ? 1u : 0u;
}

void RS485_OnLKFrame(const uint8_t *f, uint16_t n)
{
#if LK_MOTOR_DEBUG_RAW
    DBG_UART_Printf("[SNIFF] len=%u\r\n  ", (unsigned)n);
    for (uint16_t i = 0u; i < n; ++i) {
        DBG_UART_Printf("%02X ", f[i]);
        if (((i + 1u) % 16u) == 0u) {
            DBG_UART_Printf("\r\n  ");
        }
    }
    DBG_UART_Printf("\r\n");
#endif

    if (f == NULL || n < 5u) {
        return;
    }
    if (f[0] != LK_CMD_HEAD) {
        return;
    }

    uint8_t cmd = f[1];
    uint8_t id  = f[2];
    uint8_t len = f[3];
    if (id == 0u || id > 0x20u) {
        return;
    }

    if (len > 0u) {
        if (n < (uint16_t)(5u + len + 1u)) {
            return;
        }
        uint8_t dsum = 0u;
        for (uint8_t i = 0u; i < len; ++i) {
            dsum = (uint8_t)(dsum + f[5u + i]);
        }
        if (dsum != f[5u + len]) {
            return;
        }
    }

    if (cmd == LK_CMD_READ_STATUS1 && len >= 7u) {
        LK_State_t st = s_lk_state[id];
        st.bus_voltage_raw = (int16_t)((uint16_t)f[6] | ((uint16_t)f[7] << 8));
        st.bus_current_raw = (int16_t)((uint16_t)f[8] | ((uint16_t)f[9] << 8));
        st.motor_state     = f[10];
        st.error_state     = f[11];
        /* 温度以 Status2 为准；若尚无 Status2 则用 Status1 */
        if (st.valid == 0u) {
            st.temp = (int8_t)f[5];
        }
        st.status1_valid   = 1u;
        st.status1_tick_ms = HAL_GetTick();
        st.cmd             = cmd;

        __disable_irq();
        s_lk_state[id] = st;
        __enable_irq();
        return;
    }

    if ((cmd == LK_CMD_READ_STATUS2     ||
         cmd == LK_CMD_TORQUE_CONTROL   ||
         cmd == LK_CMD_SPEED_CONTROL    ||
         cmd == LK_CMD_POS_SINGLE_1     ||
         cmd == LK_CMD_POS_SINGLE_2     ||
         cmd == LK_CMD_POS_DELTA_1      ||
         cmd == LK_CMD_POS_DELTA_2) &&
        len >= 7u) {
        LK_State_t st = s_lk_state[id];
        st.cmd             = cmd;
        st.temp            = (int8_t)f[5];
        st.power_or_torque = (int16_t)((uint16_t)f[6] | ((uint16_t)f[7] << 8));
        st.speed           = (int16_t)((uint16_t)f[8] | ((uint16_t)f[9] << 8));
        st.encoder         = (uint16_t)((uint16_t)f[10] | ((uint16_t)f[11] << 8));
        st.tick_ms         = HAL_GetTick();
        st.valid           = 1u;

        __disable_irq();
        s_lk_state[id] = st;
        __enable_irq();
    }
}

uint8_t LK_GetLastStatus(uint8_t id, LK_Status_t *out)
{
    LK_State_t st;

    if (out == NULL || id == 0u || id > 0x20u) {
        return 0u;
    }

    __disable_irq();
    st = s_lk_state[id];
    __enable_irq();

    if (st.valid == 0u && st.status1_valid == 0u) {
        return 0u;
    }

    lk_copy_state_to_out(&st, out);
    return 1u;
}

void LK_JointMoveSingleTurnDegSigned(uint8_t id,
                                     int32_t angle_deg_x100_signed,
                                     uint32_t maxSpeed_dps_x100)
{
    int32_t a = lk_normalize_deg_signed_x100(angle_deg_x100_signed);
    uint16_t tgt_deg_x100;
    if (a < 0) {
        tgt_deg_x100 = (uint16_t)(a + 36000);
    } else {
        tgt_deg_x100 = (uint16_t)a;
    }

    uint8_t spinDir = LK_DEFAULT_SPIN_DIR;
    LK_Status_t st;

    if (LK_GetLastStatus(id, &st)) {
        uint16_t currU = lk_encoder_to_deg_x100(id, st.encoder);
        int32_t curr = (int32_t)currU;
        int32_t tgt  = (int32_t)tgt_deg_x100;
        int32_t diff = lk_wrap_diff_deg_x100(tgt - curr);
        spinDir = LK_SpinDirForWrappedDiff((float)diff / 100.0f);
    }

    LK_SendSingleTurnPos2(id, spinDir, tgt_deg_x100, maxSpeed_dps_x100);
}

void LK_DebugPrintStatus(uint8_t id)
{
#if LK_MOTOR_DEBUG
    LK_Status_t st;
    if (!LK_GetLastStatus(id, &st)) {
        return;
    }
    DBG_UART_Printf("[LK] id=%u model=%u temp=%dC iq/pwr=%.3f speed=%d dps enc=%u err=0x%02X bus=%.2fV %.2fA\r\n",
                    (unsigned)id,
                    (unsigned)lk_model_for_bus_id(id),
                    (int)st.temp,
                    (double)LK_ReportTorqueOrPower(id, &st),
                    (int)st.speed,
                    (unsigned)st.encoder,
                    (unsigned)st.error_state,
                    (double)LK_BusVoltageV(&st),
                    (double)LK_BusCurrentA(&st));
#else
    (void)id;
#endif
}
