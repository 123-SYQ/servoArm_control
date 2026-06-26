#include "sts_bus.h"
#include <string.h>

static void uart_flush_rx(UART_HandleTypeDef *huart)
{
    volatile uint32_t tmp;

    /* STM32F1 清 RXNE/ORE/FE/NE/IDLE 的通用方式：读 SR 后读 DR。 */
    tmp = huart->Instance->SR;
    tmp = huart->Instance->DR;
    (void)tmp;
    huart->ErrorCode = HAL_UART_ERROR_NONE;

    uint8_t b;
    while (HAL_UART_Receive(huart, &b, 1, 0) == HAL_OK) {}
}

static uint8_t checksum_cmd(uint8_t id, uint8_t len, uint8_t inst, const uint8_t *params, uint8_t nparams)
{
    uint16_t sum = (uint16_t)id + (uint16_t)len + (uint16_t)inst;
    for (uint8_t i = 0; i < nparams; i++) sum += params[i];
    return (uint8_t)(~(sum & 0xFFu));
}

// 状态包校验：~(ID + LEN + ERR + params...) 低8位取反
static uint8_t checksum_status(uint8_t id, uint8_t len, const uint8_t *tail /*len bytes: ERR..CHK*/, uint8_t tail_len_minus_chk)
{
    uint16_t sum = (uint16_t)id + (uint16_t)len;
    for (uint8_t i = 0; i < tail_len_minus_chk; i++) sum += tail[i]; // ERR + params
    return (uint8_t)(~(sum & 0xFFu));
}

void sts_bus_init(sts_bus_t *bus, UART_HandleTypeDef *huart, uint32_t tx_to_ms, uint32_t rx_to_ms)
{
    bus->huart = huart;
    bus->tx_timeout_ms = tx_to_ms;
    bus->rx_timeout_ms = rx_to_ms;
}

void sts_bus_force_polling(sts_bus_t *bus, void (*mx_uart_init)(void))
{
    UART_HandleTypeDef *huart = bus->huart;

    (void)HAL_UART_AbortReceive(huart);
    (void)HAL_UART_DMAStop(huart);

#ifdef UART_IT_IDLE
    __HAL_UART_DISABLE_IT(huart, UART_IT_IDLE);
    __HAL_UART_CLEAR_IDLEFLAG(huart);
#endif

    __HAL_UART_CLEAR_OREFLAG(huart);
    __HAL_UART_CLEAR_FEFLAG(huart);
    __HAL_UART_CLEAR_NEFLAG(huart);

    (void)HAL_UART_DeInit(huart);
    if (mx_uart_init) mx_uart_init();

    uart_flush_rx(huart);
}

static bool send_cmd(sts_bus_t *bus, uint8_t id, uint8_t inst, const uint8_t *params, uint8_t nparams)
{
    uint8_t pkt[128];
    uint8_t len = (uint8_t)(nparams + 2);
    uint16_t p = 0;

    pkt[p++] = STS_HDR;
    pkt[p++] = STS_HDR;
    pkt[p++] = id;
    pkt[p++] = len;
    pkt[p++] = inst;
    for (uint8_t i = 0; i < nparams; i++) pkt[p++] = params[i];
    pkt[p++] = checksum_cmd(id, len, inst, params, nparams);

    return (HAL_UART_Transmit(bus->huart, pkt, p, bus->tx_timeout_ms) == HAL_OK);
}

static bool recv_status(sts_bus_t *bus, uint8_t *out_id, uint8_t *out_err, uint8_t *out_params, uint8_t *out_nparams)
{
    UART_HandleTypeDef *huart = bus->huart;

    // 找 FF FF
    uint8_t b = 0, prev = 0;
    uint32_t t0 = HAL_GetTick();
    while ((HAL_GetTick() - t0) < bus->rx_timeout_ms) {
        if (HAL_UART_Receive(huart, &b, 1, 1) != HAL_OK) continue;
        if (prev == STS_HDR && b == STS_HDR) break;
        prev = b;
    }
    if (!(prev == STS_HDR && b == STS_HDR)) return false;

    uint8_t id = 0, len = 0;
    if (HAL_UART_Receive(huart, &id, 1, 20) != HAL_OK) return false;
    if (HAL_UART_Receive(huart, &len, 1, 20) != HAL_OK) return false;
    if (len < 2) return false;

    uint8_t tail[96];
    if (len > sizeof(tail)) return false;
    if (HAL_UART_Receive(huart, tail, len, bus->rx_timeout_ms) != HAL_OK) return false;

    uint8_t err = tail[0];
    uint8_t nparams = (uint8_t)(len - 2);
    uint8_t chk = tail[len - 1];

    uint8_t calc = checksum_status(id, len, tail, (uint8_t)(len - 1));
    if (calc != chk) return false;

    if (out_id) *out_id = id;
    if (out_err) *out_err = err;
    if (out_nparams) *out_nparams = nparams;
    if (out_params && nparams) memcpy(out_params, &tail[1], nparams);
    return true;
}

bool sts_ping(sts_bus_t *bus, uint8_t id)
{
    uart_flush_rx(bus->huart);
    if (!send_cmd(bus, id, STS_INST_PING, NULL, 0)) return false;

    uint8_t rid=0, err=0, n=0, params[8];
    if (!recv_status(bus, &rid, &err, params, &n)) return false;
    return (rid == id) && (err == 0);
}

bool sts_read_ex(sts_bus_t *bus, uint8_t id, uint8_t addr, uint8_t len,
                 uint8_t *out, uint8_t *status_err_out)
{
    uart_flush_rx(bus->huart);
    uint8_t p[2] = {addr, len};
    if (!send_cmd(bus, id, STS_INST_READ, p, 2)) {
        return false;
    }

    uint8_t rid = 0u;
    uint8_t err = 0u;
    uint8_t n = 0u;
    uint8_t params[64];
    if (!recv_status(bus, &rid, &err, params, &n)) {
        return false;
    }
    if (status_err_out != NULL) {
        *status_err_out = err;
    }
    if (rid != id || err != 0u || n != len) {
        return false;
    }
    if (out != NULL && len > 0u) {
        memcpy(out, params, len);
    }
    return true;
}

bool sts_read(sts_bus_t *bus, uint8_t id, uint8_t addr, uint8_t len, uint8_t *out)
{
    return sts_read_ex(bus, id, addr, len, out, NULL);
}

bool sts_write_ex(sts_bus_t *bus, uint8_t id, uint8_t addr, const uint8_t *data, uint8_t len,
                  uint8_t *status_err_out)
{
    uart_flush_rx(bus->huart);

    uint8_t p[1 + 64];
    if (len > 64u) {
        return false;
    }
    p[0] = addr;
    if (len > 0u && data != NULL) {
        memcpy(&p[1], data, len);
    }

    if (!send_cmd(bus, id, STS_INST_WRITE, p, (uint8_t)(len + 1u))) {
        return false;
    }

    if (id == STS_BROADCAST_ID) {
        if (status_err_out != NULL) {
            *status_err_out = 0u;
        }
        return true;
    }

    uint8_t rid = 0u;
    uint8_t err = 0u;
    uint8_t n = 0u;
    uint8_t params[8];
    if (!recv_status(bus, &rid, &err, params, &n)) {
        return false;
    }
    if (status_err_out != NULL) {
        *status_err_out = err;
    }
    return (rid == id) && (err == 0u);
}

bool sts_write(sts_bus_t *bus, uint8_t id, uint8_t addr, const uint8_t *data, uint8_t len)
{
    return sts_write_ex(bus, id, addr, data, len, NULL);
}

bool sts_read_present_pos_ex(sts_bus_t *bus, uint8_t id, uint16_t *out_pos, uint8_t *status_err_out)
{
    uint8_t b[2];
    if (!sts_read_ex(bus, id, STS_ADDR_PRESENT_POS, 2u, b, status_err_out)) {
        return false;
    }
    if (out_pos != NULL) {
        *out_pos = (uint16_t)b[0] | ((uint16_t)b[1] << 8);
    }
    return true;
}

bool sts_read_present_pos(sts_bus_t *bus, uint8_t id, uint16_t *out_pos)
{
    return sts_read_present_pos_ex(bus, id, out_pos, NULL);
}

bool sts_set_torque_ex(sts_bus_t *bus, uint8_t id, uint8_t on, uint8_t *status_err_out)
{
    uint8_t v = (on != 0u) ? 1u : 0u;
    return sts_write_ex(bus, id, STS_ADDR_TORQUE_SW, &v, 1u, status_err_out);
}

bool sts_set_torque(sts_bus_t *bus, uint8_t id, uint8_t on)
{
    return sts_set_torque_ex(bus, id, on, NULL);
}

bool sts_write_goal_pos_ex(sts_bus_t *bus, uint8_t id, uint16_t pos, uint16_t time_ms, uint16_t speed,
                           uint8_t *status_err_out)
{
    uint8_t d[6];
    d[0] = (uint8_t)(pos & 0xFFu);
    d[1] = (uint8_t)(pos >> 8);
    d[2] = (uint8_t)(time_ms & 0xFFu);
    d[3] = (uint8_t)(time_ms >> 8);
    d[4] = (uint8_t)(speed & 0xFFu);
    d[5] = (uint8_t)(speed >> 8);
    return sts_write_ex(bus, id, STS_ADDR_GOAL_POS, d, 6u, status_err_out);
}

bool sts_write_goal_pos(sts_bus_t *bus, uint8_t id, uint16_t pos, uint16_t time_ms, uint16_t speed)
{
    return sts_write_goal_pos_ex(bus, id, pos, time_ms, speed, NULL);
}

// ===== 生产/配置：EPROM 保护锁与 ID 设置 =====
// 手册说明：广播 ID(0xFE) 写指令不会有返回；修改 ID 前需关闭 EPROM 保护锁，否则掉电不保存。

bool sts_eprom_unlock(sts_bus_t *bus, uint8_t id_or_broadcast)
{
    uint8_t v = 0;
    return sts_write(bus, id_or_broadcast, STS_ADDR_LOCK_FLAG, &v, 1);
}

bool sts_eprom_lock(sts_bus_t *bus, uint8_t id_or_broadcast)
{
    uint8_t v = 1;
    return sts_write(bus, id_or_broadcast, STS_ADDR_LOCK_FLAG, &v, 1);
}

bool sts_set_id_by_broadcast(sts_bus_t *bus, uint8_t new_id, bool lock_back)
{
    // 仅适用于“总线上只有一颗舵机”的生产工位/单舵机接线
    if (!sts_eprom_unlock(bus, STS_BROADCAST_ID)) return false;
    HAL_Delay(10);

    uint8_t v = new_id;
    if (!sts_write(bus, STS_BROADCAST_ID, STS_ADDR_ID, &v, 1)) return false;
    HAL_Delay(30);

    if (lock_back) {
        (void)sts_eprom_lock(bus, STS_BROADCAST_ID);
        HAL_Delay(10);
    }
    return true;
}

bool sts_set_id(sts_bus_t *bus, uint8_t old_id, uint8_t new_id, bool lock_back)
{
    // 更稳妥：可用旧 ID 读回验证
    if (!sts_eprom_unlock(bus, old_id)) return false;
    HAL_Delay(10);

    uint8_t v = new_id;
    if (!sts_write(bus, old_id, STS_ADDR_ID, &v, 1)) return false;
    HAL_Delay(30);

    if (lock_back) {
        (void)sts_eprom_lock(bus, old_id);
        HAL_Delay(10);
    }

    // 读回验证（若舵机立即切换到 new_id，这一步会失败；因此先读 old_id，失败则 ping new_id）
    uint8_t rd = 0;
    if (sts_read(bus, old_id, STS_ADDR_ID, 1, &rd)) {
        return (rd == new_id);
    }
    return sts_ping(bus, new_id);
}

bool sts_sync_write(sts_bus_t *bus, uint8_t addr, uint8_t per_len,
                    const uint8_t *ids, uint8_t n, const uint8_t *payload)
{
    if (!ids || !payload || n == 0) return false;

    uint8_t p[2 + 12*(1+6)]; // 够 6 个舵机*6字节
    uint16_t idx = 0;
    p[idx++] = addr;
    p[idx++] = per_len;

    for (uint8_t i = 0; i < n; i++) {
        p[idx++] = ids[i];
        memcpy(&p[idx], &payload[i * per_len], per_len);
        idx += per_len;
    }

    uart_flush_rx(bus->huart);
    return send_cmd(bus, STS_BROADCAST_ID, STS_INST_SYNC_WRITE, p, (uint8_t)idx);
}

bool sts_sync_write_goal_pos(sts_bus_t *bus,
                             const uint8_t *ids, uint8_t n,
                             const uint16_t *pos_raw, uint16_t time_ms, uint16_t speed)
{
    if (!ids || !pos_raw || n == 0) return false;

    uint8_t payload[12 * 6];
    for (uint8_t i = 0; i < n; i++) {
        uint16_t pos = pos_raw[i];
        uint8_t *p = &payload[i * 6];
        p[0] = (uint8_t)(pos & 0xFF);     p[1] = (uint8_t)(pos >> 8);
        p[2] = (uint8_t)(time_ms & 0xFF); p[3] = (uint8_t)(time_ms >> 8);
        p[4] = (uint8_t)(speed & 0xFF);   p[5] = (uint8_t)(speed >> 8);
    }
    return sts_sync_write(bus, STS_ADDR_GOAL_POS, 6, ids, n, payload);
}

bool sts_sync_write_goal_pos_i16(sts_bus_t *bus,
                                 const uint8_t *ids, uint8_t n,
                                 const int16_t *pos_step, uint16_t time_ms, uint16_t speed)
{
    if (!ids || !pos_step || n == 0) return false;

    uint8_t payload[12 * 6];
    for (uint8_t i = 0; i < n; i++) {
        uint16_t pos = (uint16_t)pos_step[i];
        uint8_t *p = &payload[i * 6];
        p[0] = (uint8_t)(pos & 0xFF);     p[1] = (uint8_t)(pos >> 8);
        p[2] = (uint8_t)(time_ms & 0xFF); p[3] = (uint8_t)(time_ms >> 8);
        p[4] = (uint8_t)(speed & 0xFF);   p[5] = (uint8_t)(speed >> 8);
    }
    return sts_sync_write(bus, STS_ADDR_GOAL_POS, 6, ids, n, payload);
}
