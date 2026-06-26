#include "knob_servo.h"
#include <string.h>
#include <stddef.h>

// ===== Flash 存储（STM32F103 通用）=====
#ifndef FLASH_BASE
#define FLASH_BASE 0x08000000u
#endif

#define KNOB_MAGIC 0x305A4E4Bu  // 'KNZ0'

#ifndef KNOB_INIT_SETTLE_MS
#define KNOB_INIT_SETTLE_MS  120u
#endif

#ifndef KNOB_ONLINE_PING_RETRY
#define KNOB_ONLINE_PING_RETRY  3u
#endif

#ifndef KNOB_READ_POS_RETRY
#define KNOB_READ_POS_RETRY  2u
#endif

#ifndef KNOB_EXT_POS_BIAS_TURN
#define KNOB_EXT_POS_BIAS_TURN  1
#endif

static inline int32_t steps_to_deg_x100(int32_t steps)
{
    return (int32_t)(((int64_t)steps * 36000) / (int64_t)KNOB_POS_MOD);
}

static inline int32_t deg_x100_to_steps(int32_t deg_x100)
{
    int64_t den = 36000;
    int64_t num = (int64_t)deg_x100 * (int64_t)KNOB_POS_MOD;
    if (num >= 0) num += den / 2;
    else          num -= den / 2;
    return (int32_t)(num / den);
}

static inline uint16_t knob_mod_u16(uint16_t v, uint16_t mod)
{
    if (mod == 0u) return v;
    return (uint16_t)(v % mod);
}

static inline uint16_t mod4096_u16(uint16_t v)
{
    return knob_mod_u16(v, KNOB_POS_MOD);
}

static inline int16_t raw_to_signed_steps(uint16_t raw)
{
    raw = knob_mod_u16(raw, KNOB_POS_MOD);
    return (raw <= 2047u) ? (int16_t)raw : (int16_t)raw - 4096;
}

static inline uint16_t signed_steps_to_raw(int32_t steps)
{
    int32_t m = steps % 4096;
    if (m < 0) m += 4096;
    return (uint16_t)m;
}

static inline int32_t raw_to_signed_steps_pos(uint16_t raw)
{
    return raw_to_signed_steps(raw);
}

static inline uint16_t signed_steps_to_raw_pos(int32_t steps)
{
    return signed_steps_to_raw(steps);
}

static inline int16_t knob_pos_u16_to_signed(uint16_t raw)
{
    return (int16_t)raw;
}

static inline uint16_t knob_pos_signed_to_u16(int16_t pos)
{
    return (uint16_t)pos;
}

static inline int knob_is_phase_multi(const knob_servo_t *ks, int idx)
{
    if (ks == NULL || idx < 0 || idx >= KNOB_SERVO_N) {
        return 0;
    }
    return (int)((ks->phase_multi_mask & (uint8_t)(1u << idx)) != 0u);
}

/* 多圈读数：线性差分后折到 ±720°（8192 步） */
static int32_t knob_rel_steps_fold_multi(int32_t rel_s)
{
    const int32_t lim = (int32_t)KNOB_POS_MOD * 2;

    while (rel_s > lim) rel_s -= (int32_t)KNOB_POS_MOD;
    while (rel_s < -lim) rel_s += (int32_t)KNOB_POS_MOD;
    return rel_s;
}

/* 相对零点步数：多圈=折到±720°；单圈=环上最短差 */
static int32_t knob_rel_steps_signed(const knob_servo_t *ks, int idx, uint16_t abs_raw)
{
    if (knob_is_phase_multi(ks, idx)) {
        return knob_rel_steps_fold_multi((int32_t)abs_raw - (int32_t)ks->zero.zero_raw[idx]);
    }
    {
        int32_t z = (int32_t)mod4096_u16(ks->zero.zero_raw[idx]);
        int32_t a = (int32_t)mod4096_u16(abs_raw);
        int32_t diff = a - z;

        while (diff > 2047) diff -= 4096;
        while (diff < -2048) diff += 4096;
        return diff;
    }
}

static inline int16_t knob_goal_i16_from_rel_steps(const knob_servo_t *ks, int idx, int32_t rel_steps)
{
    int32_t goal = (int32_t)ks->zero.zero_raw[idx] + rel_steps;

    return (int16_t)(uint16_t)goal;
}

static inline int32_t knob_deg_x100_clamp_read(const knob_servo_t *ks, int idx, int32_t deg_x100)
{
    int32_t lim = knob_is_phase_multi(ks, idx)
                      ? (int32_t)KNOB_DEG_X100_SET_LIMIT
                      : (int32_t)KNOB_DEG_X100_LIMIT;

    if (deg_x100 > (lim - 1)) return lim - 1;
    if (deg_x100 < -lim) return -lim;
    return deg_x100;
}

static inline uint16_t knob_pos_store_u16(const knob_servo_t *ks, int idx, uint16_t raw_bus)
{
    if (knob_is_phase_multi(ks, idx)) {
        return raw_bus;
    }
    return mod4096_u16(raw_bus);
}

// 真正最近点：将 0..4095 目标映射到“当前位置附近”的有符号扩展位置（int16）
static inline int16_t choose_target_nearest_ext(uint16_t cur_raw, uint16_t tgt_raw_12b)
{
    const int32_t ext_bias = 4096 * (int32_t)KNOB_EXT_POS_BIAS_TURN;
    int32_t cur_mod = (int32_t)mod4096_u16(cur_raw);
    int32_t tgt_mod = (int32_t)mod4096_u16(tgt_raw_12b);
    int32_t cur_ext = cur_mod + ext_bias;
    int32_t diff = tgt_mod - cur_mod;
    int32_t target;

    while (diff > 2047) diff -= 4096;
    while (diff < -2048) diff += 4096;

    /* 目标统一偏置到正向扩展圈，规避负角目标无法到达的机构限制。 */
    target = cur_ext + diff;
    if (target > 32766) target = 32766;
    if (target < -32766) target = -32766;
    return (int16_t)target;
}

/* set 目标：多圈=零点+rel；单圈=当前位置+环上最短差 */
static int16_t knob_goal_from_rel_set(const knob_servo_t *ks, int ch,
                                      uint16_t cur_raw, uint16_t rel_raw)
{
    if (knob_is_phase_multi(ks, ch)) {
        return knob_goal_i16_from_rel_steps(ks, ch, raw_to_signed_steps_pos(rel_raw));
    }
    {
        uint16_t tgt_abs = mod4096_u16(knob_abs_from_rel(ks, ch, rel_raw));
        return choose_target_nearest_ext(cur_raw, tgt_abs);
    }
}

static int16_t knob_goal_from_deg_set(const knob_servo_t *ks, int ch,
                                      int16_t cur_signed, int32_t steps,
                                      uint16_t *goal_abs_out)
{
    int32_t goal;

    if (knob_is_phase_multi(ks, ch)) {
        goal = (int32_t)ks->zero.zero_raw[ch] + steps;
    } else {
        uint16_t rel_raw = signed_steps_to_raw_pos(steps);
        uint16_t goal_mod = mod4096_u16(knob_abs_from_rel(ks, ch, rel_raw));
        int16_t goal_st = knob_goal_from_rel_set(ks, ch,
                                                  knob_pos_signed_to_u16(cur_signed),
                                                  rel_raw);
        if (goal_abs_out != NULL) {
            *goal_abs_out = goal_mod;
        }
        return goal_st;
    }

    if (goal_abs_out != NULL) {
        *goal_abs_out = (uint16_t)(uint16_t)goal;
    }
    if (goal > 32767) goal = 32767;
    if (goal < -32768) goal = -32768;
    return (int16_t)(uint16_t)goal;
}


// STM32F1 的 Flash 容量寄存器（多数芯片/兼容芯片都支持）
// 若读到异常值，做一个保守兜底，避免写到离谱地址。
static uint16_t flash_size_kb(void)
{
    uint16_t kb = *((uint16_t*)0x1FFFF7E0);
    if (kb < 16u || kb > 512u) kb = 128u; // 兜底：常见 F103C8/CB
    return kb;
}
static uint32_t flash_page_size(void) { return (flash_size_kb() <= 128u) ? 1024u : 2048u; }
static uint32_t flash_store_addr(void)
{
    uint32_t size = (uint32_t)flash_size_kb() * 1024u;
    return FLASH_BASE + size - flash_page_size();
}

static uint16_t crc_xor16(const void *buf, uint16_t len)
{
    const uint8_t *p = (const uint8_t*)buf;
    uint16_t x = 0;
    for (uint16_t i = 0; i < len; i++) x ^= p[i];
    return x;
}

static uint16_t zero_crc_calc(const knob_zero_store_t *z)
{
    // 不含 crc_xor 字段本身：用 offsetof 防止结构体对齐填充导致的计算错误
    return crc_xor16(z, (uint16_t)offsetof(knob_zero_store_t, crc_xor));
}

static bool knob_ping_retry(knob_servo_t *ks, int idx)
{
    for (uint8_t k = 0u; k < (uint8_t)KNOB_ONLINE_PING_RETRY; k++) {
        if (sts_ping(&ks->bus, ks->ids[idx])) {
            return true;
        }
        HAL_Delay(4u);
    }
    return false;
}

static bool knob_read_abs_retry(knob_servo_t *ks, int idx, uint16_t *abs_out)
{
    uint16_t v = 0u;

    for (uint8_t k = 0u; k < (uint8_t)KNOB_READ_POS_RETRY; k++) {
        if (sts_read_present_pos(&ks->bus, ks->ids[idx], &v)) {
            if (abs_out != NULL) {
                *abs_out = v;
            }
            return true;
        }
        HAL_Delay(2u);
    }
    return false;
}

static void knob_detect_online(knob_servo_t *ks)
{
    ks->online_mask = 0;
    for (int i = 0; i < KNOB_SERVO_N; i++) {
        if (knob_ping_retry(ks, i)) {
            ks->online_mask |= (1u << i);
        }
        HAL_Delay(10);
    }
}

static void knob_detect_phase(knob_servo_t *ks)
{
    uint8_t v = 0u;
    uint8_t err = 0u;

    ks->phase_multi_mask = 0u;
    for (int i = 0; i < KNOB_SERVO_N; i++) {
        if ((ks->online_mask & (1u << i)) == 0u) continue;
        if (sts_read_ex(&ks->bus, ks->ids[i], STS_ADDR_PHASE, 1u, &v, &err)) {
            if ((v & STS_PHASE_BIT4_MULTI) != 0u) {
                ks->phase_multi_mask |= (uint8_t)(1u << i);
            }
        }
    }
}

void knob_servo_init(knob_servo_t *ks, UART_HandleTypeDef *huart3, void (*mx_u3_init)(void))
{
    memset(ks, 0, sizeof(*ks));
	
	  for (int i = 0; i < KNOB_SERVO_N; i++) ks->last_abs_raw[i] = KNOB_REL_SKIP;
    ks->last_abs_valid_mask = 0;
	
    for (int i = 0; i < KNOB_SERVO_N; i++) ks->ids[i] = (uint8_t)(i + 1);

    sts_bus_init(&ks->bus, huart3, 50, 80);
    sts_bus_force_polling(&ks->bus, mx_u3_init);
    HAL_Delay((uint32_t)KNOB_INIT_SETTLE_MS);

    ks->mode = KNOB_MODE_MANUAL;

    // zero 默认全0；用户可校准保存
    ks->zero.magic = KNOB_MAGIC;
    ks->zero.crc_xor = zero_crc_calc(&ks->zero);


    knob_detect_online(ks);
    if (ks->online_mask == 0u) {
        HAL_Delay((uint32_t)KNOB_INIT_SETTLE_MS);
        knob_detect_online(ks);
    }
    knob_detect_phase(ks);
}

uint8_t knob_servo_scan(knob_servo_t *ks, uint8_t id_min, uint8_t id_max)
{
    uint8_t ok = 0;
    for (uint8_t id = id_min; id <= id_max; id++) {
        if (sts_ping(&ks->bus, id)) ok++;
        HAL_Delay(10);
    }
    return ok;
}

// ===== 产线/配置：设置舵机 ID =====
bool knob_set_id_one_by_broadcast(knob_servo_t *ks, uint8_t new_id, bool lock_back)
{
    // 广播写无回包，函数只保证“指令已发出”。验证需靠后续扫描。
    bool ok = sts_set_id_by_broadcast(&ks->bus, new_id, lock_back);
    HAL_Delay(50);
    // 尝试：若舵机立即生效，ping new_id 会 OK；若需掉电重启才生效，则 ping 可能仍旧是旧 ID。
    return ok;
}

bool knob_set_id_known(knob_servo_t *ks, uint8_t old_id, uint8_t new_id, bool lock_back)
{
    bool ok = sts_set_id(&ks->bus, old_id, new_id, lock_back);
    HAL_Delay(50);
    return ok;
}

bool knob_zero_load(knob_servo_t *ks)
{
    uint32_t addr = flash_store_addr();
    const knob_zero_store_t *pz = (const knob_zero_store_t*)addr;

    if (pz->magic != KNOB_MAGIC) return false;

    knob_zero_store_t tmp;
    memcpy(&tmp, pz, sizeof(tmp));
    if (tmp.crc_xor != zero_crc_calc(&tmp)) return false;

    ks->zero = tmp;
    return true;
}

bool knob_zero_save(knob_servo_t *ks)
{
    uint32_t addr = flash_store_addr();

    ks->zero.magic = KNOB_MAGIC;
    ks->zero.crc_xor = zero_crc_calc(&ks->zero);

    HAL_FLASH_Unlock();
#ifdef FLASH_FLAG_EOP
    uint32_t flags = 0;
    flags |= FLASH_FLAG_EOP;

    #ifdef FLASH_FLAG_PGERR
    flags |= FLASH_FLAG_PGERR;
    #endif

    // F1 常见是 WRPERR；有的系列/版本是 WRPRTERR
    #ifdef FLASH_FLAG_WRPERR
    flags |= FLASH_FLAG_WRPERR;
    #endif
    #ifdef FLASH_FLAG_WRPRTERR
    flags |= FLASH_FLAG_WRPRTERR;
    #endif

    // 有些 HAL 还会有 OPERR（可选）
    #ifdef FLASH_FLAG_OPERR
    flags |= FLASH_FLAG_OPERR;
    #endif

    __HAL_FLASH_CLEAR_FLAG(flags);
#endif


    FLASH_EraseInitTypeDef erase = {0};
    uint32_t page_error = 0;
    erase.TypeErase   = FLASH_TYPEERASE_PAGES;
    erase.PageAddress = addr;
    erase.NbPages     = 1;

    if (HAL_FLASHEx_Erase(&erase, &page_error) != HAL_OK) {
        HAL_FLASH_Lock();
        return false;
    }

    // 逐 halfword 写入（结构体大小务必是 2 的倍数；若后续改结构体，这里要同步改）
    const uint16_t *src = (const uint16_t*)&ks->zero;
    const size_t hw_cnt = sizeof(knob_zero_store_t) / 2;
    for (size_t i = 0; i < hw_cnt; i++) {
        if (HAL_FLASH_Program(FLASH_TYPEPROGRAM_HALFWORD, addr + (uint32_t)(i * 2), src[i]) != HAL_OK) {
            HAL_FLASH_Lock();
            return false;
        }
    }

    HAL_FLASH_Lock();
    return true;
}

uint16_t knob_rel_from_abs(const knob_servo_t *ks, int idx, uint16_t abs_raw)
{
    return signed_steps_to_raw_pos(knob_rel_steps_signed(ks, idx, abs_raw));
}

uint16_t knob_abs_from_rel(const knob_servo_t *ks, int idx, uint16_t rel_raw)
{
    if (knob_is_phase_multi(ks, idx)) {
        return (uint16_t)(uint16_t)knob_goal_i16_from_rel_steps(ks, idx,
                                                                 raw_to_signed_steps_pos(rel_raw));
    }
    uint16_t z = mod4096_u16(ks->zero.zero_raw[idx]);
    uint16_t rr = mod4096_u16(rel_raw);
    return (uint16_t)((z + rr) % KNOB_POS_MOD);
}

bool knob_zero_calibrate_now(knob_servo_t *ks)
{
    // 读取“在线舵机”的绝对位置作为“12点零点”。离线的不动。
    bool any_ok = false;
    for (int i = 0; i < KNOB_SERVO_N; i++) {
        if ((ks->online_mask & (1u << i)) == 0) continue;

        uint16_t abs_pos = 0;
        if (!sts_read_present_pos(&ks->bus, ks->ids[i], &abs_pos)) {
            // 单个失败就把它下线，但不影响其它舵机标定
            ks->online_mask &= ~(1u << i);
            ks->last_abs_valid_mask &= ~(1u << i);
            continue;
        }
        ks->zero.zero_raw[i] = knob_pos_store_u16(ks, i, abs_pos);
        ks->last_abs_raw[i] = ks->zero.zero_raw[i];
        ks->last_abs_valid_mask |= (1u << i);
        any_ok = true;        HAL_Delay(5);
    }
    if (!any_ok) return false;
    return knob_zero_save(ks);
}

void knob_set_mode(knob_servo_t *ks, knob_mode_t mode)
{
    ks->mode = mode;
    for (int i = 0; i < KNOB_SERVO_N; i++) {
        if ((ks->online_mask & (1u << i)) == 0) continue;

        if (!sts_set_torque(&ks->bus, ks->ids[i], (mode == KNOB_MODE_LOCKED) ? 1 : 0)) {
            // 写失败：标离线，避免后续一直卡这颗
            ks->online_mask &= ~(1u << i);
            ks->last_abs_valid_mask &= ~(1u << i);
        }
        HAL_Delay(2);
    }
}

bool knob_manual_read_rel(knob_servo_t *ks, uint16_t rel_out[KNOB_SERVO_N])
{
    bool any_ok = false;

    for (int i = 0; i < KNOB_SERVO_N; i++) {
        if ((ks->online_mask & (1u << i)) == 0) {
            if (!knob_ping_retry(ks, i)) {
                rel_out[i] = 0xFFFF; // 离线标记
                continue;
            }
            ks->online_mask |= (1u << i);
        }

        uint16_t abs_pos = 0;
        if (!knob_read_abs_retry(ks, i, &abs_pos)) {
            // 本次读失败：先当作离线，避免一直卡
            ks->online_mask &= ~(1u << i);
            rel_out[i] = 0xFFFF;
            continue;
        }
				
				ks->last_abs_raw[i] = knob_pos_store_u16(ks, i, abs_pos);
				ks->last_abs_valid_mask |= (1u << i);

        rel_out[i] = knob_rel_from_abs(ks, i, abs_pos);
        any_ok = true;
        HAL_Delay(2);
    }

    return any_ok;
}

int knob_is_near_rel_goal(const knob_servo_t *ks, int idx,
                          uint16_t rel_goal, uint16_t abs_raw, uint16_t tol_raw)
{
    if (ks == NULL || idx < 0 || idx >= KNOB_SERVO_N) {
        return 0;
    }
    if (knob_is_phase_multi(ks, idx)) {
        int32_t rel_cur = knob_rel_steps_signed(ks, idx, abs_raw);
        int32_t err = rel_cur - raw_to_signed_steps_pos(rel_goal);

        if (err < 0) err = -err;
        return (err <= (int32_t)tol_raw) ? 1 : 0;
    }
    {
        uint16_t rel = knob_rel_from_abs(ks, idx, abs_raw);
        int32_t diff = (int32_t)mod4096_u16(rel) - (int32_t)mod4096_u16(rel_goal);

        while (diff > 2047) diff -= 4096;
        while (diff < -2048) diff += 4096;
        if (diff < 0) diff = -diff;
        return (diff <= (int32_t)tol_raw) ? 1 : 0;
    }
}

bool knob_locked_write_rel(knob_servo_t *ks,
                           const uint16_t rel_cmd[KNOB_SERVO_N],
                           uint16_t time_ms, uint16_t speed)
{
    uint8_t  ids_on[KNOB_SERVO_N];
    int16_t  pos_on[KNOB_SERVO_N];
    uint8_t  n = 0;

    for (int i = 0; i < KNOB_SERVO_N; i++) {
        if ((ks->online_mask & (1u << i)) == 0) continue;
        if (rel_cmd[i] == KNOB_REL_SKIP) continue; // 本次不控制该舵机

        uint16_t cur_raw = 0;
        if (!knob_read_abs_retry(ks, i, &cur_raw)) {
            ks->online_mask &= ~(1u << i);
            ks->last_abs_valid_mask &= ~(1u << i);
            continue;
        }
        ks->last_abs_raw[i] = knob_pos_store_u16(ks, i, cur_raw);
        ks->last_abs_valid_mask |= (1u << i);

        ids_on[n] = ks->ids[i];
        pos_on[n] = knob_goal_from_rel_set(ks, i, cur_raw, rel_cmd[i]);
        n++;
    }

    if (n == 0) return false;
    return sts_sync_write_goal_pos_i16(&ks->bus, ids_on, n, pos_on, time_ms, speed);
}

bool knob_locked_hold_current(knob_servo_t *ks, uint16_t time_ms, uint16_t speed)
{
    uint8_t  ids_on[KNOB_SERVO_N];
    uint16_t abs_on[KNOB_SERVO_N];
    uint8_t  n = 0;

    for (int i = 0; i < KNOB_SERVO_N; i++) {
        if ((ks->online_mask & (1u << i)) == 0) continue;

        uint16_t cur_abs = 0;
        if (!sts_read_present_pos(&ks->bus, ks->ids[i], &cur_abs)) {
            ks->online_mask &= ~(1u << i);
            ks->last_abs_valid_mask &= ~(1u << i);
            continue;
        }

        cur_abs = mod4096_u16(cur_abs);
        ks->last_abs_raw[i] = cur_abs;
        ks->last_abs_valid_mask |= (1u << i);

        ids_on[n] = ks->ids[i];
        abs_on[n] = cur_abs;
        n++;
        HAL_Delay(2);
    }

    if (n == 0) return false;

    // 开扭矩（只对在线）
    for (uint8_t k = 0; k < n; k++) {
        (void)sts_set_torque(&ks->bus, ids_on[k], 1);
        HAL_Delay(2);
    }

    // 目标=当前位置 -> 基本不动，直接进入“保持”
    return sts_sync_write_goal_pos(&ks->bus, ids_on, n, abs_on, time_ms, speed);
}

int32_t knob_raw_to_deg_x100_signed(uint16_t raw)
{
    return steps_to_deg_x100(raw_to_signed_steps_pos(raw));
}

uint32_t knob_raw_to_deg_x100_0_360(uint16_t raw)
{
    raw = mod4096_u16(raw);
    return (uint32_t)((uint32_t)raw * 36000u / KNOB_POS_MOD);
}

int32_t knob_rel_to_deg_x100_signed(uint16_t rel_raw)
{
    return knob_raw_to_deg_x100_signed(rel_raw);
}

uint32_t knob_rel_to_deg_x100_0_360(uint16_t rel_raw)
{
    return knob_raw_to_deg_x100_0_360(rel_raw);
}

uint16_t knob_deg_x100_to_rel_signed(int32_t deg_x100)
{
    int32_t steps;

    if (deg_x100 > (KNOB_DEG_X100_LIMIT - 1)) deg_x100 = KNOB_DEG_X100_LIMIT - 1;
    if (deg_x100 < -KNOB_DEG_X100_LIMIT) deg_x100 = -KNOB_DEG_X100_LIMIT;

    steps = deg_x100_to_steps(deg_x100);
    return signed_steps_to_raw_pos(steps);
}

uint16_t knob_deg_x100_to_rel_0_360(uint32_t deg_x100)
{
    uint64_t num;

    deg_x100 %= 36000u;
    num = (uint64_t)deg_x100 * (uint64_t)KNOB_POS_MOD + 18000u;
    return (uint16_t)((uint32_t)(num / 36000u) % KNOB_POS_MOD);
}

bool knob_manual_read_rel_deg_signed_x100(knob_servo_t *ks, int32_t deg_out[KNOB_SERVO_N])
{
    uint16_t rel[KNOB_SERVO_N];
    if (!knob_manual_read_rel(ks, rel)) return false;

    bool any_ok = false;
    for (int i = 0; i < KNOB_SERVO_N; i++) {
        if (rel[i] == KNOB_REL_SKIP) {
            deg_out[i] = KNOB_DEG_SKIP;
        } else {
            int32_t rel_steps = knob_rel_steps_signed(ks, i, ks->last_abs_raw[i]);
            int32_t deg_x100 = steps_to_deg_x100(rel_steps);

            deg_out[i] = knob_deg_x100_clamp_read(ks, i, deg_x100);
            any_ok = true;
        }
    }
    return any_ok;
}

bool knob_manual_read_rel_deg0_360_x100(knob_servo_t *ks, uint32_t deg_out[KNOB_SERVO_N])
{
    uint16_t rel[KNOB_SERVO_N];
    if (!knob_manual_read_rel(ks, rel)) return false;

    bool any_ok = false;
    for (int i = 0; i < KNOB_SERVO_N; i++) {
        if (rel[i] == KNOB_REL_SKIP) {
            deg_out[i] = 0xFFFFFFFFu;
        } else {
            deg_out[i] = (uint32_t)((uint32_t)rel[i] * 36000u / KNOB_POS_MOD);
            any_ok = true;
        }
    }
    return any_ok;
}

bool knob_locked_write_deg_signed_x100(knob_servo_t *ks,
                                      const int32_t deg_cmd[KNOB_SERVO_N],
                                      uint16_t time_ms, uint16_t speed)
{
    uint16_t rel_cmd[KNOB_SERVO_N];
    for (int i = 0; i < KNOB_SERVO_N; i++) {
        if (deg_cmd[i] == KNOB_DEG_SKIP) rel_cmd[i] = KNOB_REL_SKIP;
        else rel_cmd[i] = knob_deg_x100_to_rel_signed(deg_cmd[i]);
    }
    return knob_locked_write_rel(ks, rel_cmd, time_ms, speed);
}

bool knob_locked_write_deg0_360_x100(knob_servo_t *ks,
                                    const uint32_t deg_cmd[KNOB_SERVO_N],
                                    uint16_t time_ms, uint16_t speed)
{
    uint16_t rel_cmd[KNOB_SERVO_N];
    for (int i = 0; i < KNOB_SERVO_N; i++) {
        if (deg_cmd[i] == 0xFFFFFFFFu) rel_cmd[i] = KNOB_REL_SKIP;
        else rel_cmd[i] = knob_deg_x100_to_rel_0_360(deg_cmd[i]);
    }
    return knob_locked_write_rel(ks, rel_cmd, time_ms, speed);
}

bool knob_write_one_rel_signed_x100(knob_servo_t *ks,
                                    uint8_t ch,
                                    int32_t deg_x100,
                                    uint16_t time_ms,
                                    uint16_t speed,
                                    knob_one_write_result_t *result_out)
{
    int32_t steps;
    uint16_t rel_raw;
    uint16_t goal_abs = 0u;
    int16_t  goal_ext;
    uint16_t raw_bus = 0u;
    int16_t  cur_signed;
    uint8_t  sts_id;
    uint8_t  rd_err = 0u;

    if (ks == NULL || result_out == NULL || ch >= (uint8_t)KNOB_SERVO_N) {
        return false;
    }
    memset(result_out, 0, sizeof(*result_out));
    if ((ks->online_mask & (uint8_t)(1u << ch)) == 0u) {
        return false;
    }

    sts_id = ks->ids[ch];
    result_out->sts_id = sts_id;
    if (deg_x100 > KNOB_DEG_X100_SET_LIMIT) deg_x100 = KNOB_DEG_X100_SET_LIMIT;
    if (deg_x100 < -KNOB_DEG_X100_SET_LIMIT) deg_x100 = -KNOB_DEG_X100_SET_LIMIT;
    steps = deg_x100_to_steps(deg_x100);
    rel_raw = signed_steps_to_raw_pos(steps);
    result_out->rel_raw = rel_raw;

    if (!sts_read_present_pos_ex(&ks->bus, sts_id, &raw_bus, &rd_err)) {
        result_out->read_err = rd_err;
        return false;
    }
    cur_signed = knob_pos_u16_to_signed(raw_bus);
    result_out->abs_before = knob_pos_store_u16(ks, (int)ch, raw_bus);
    ks->last_abs_raw[ch] = result_out->abs_before;
    ks->last_abs_valid_mask |= (uint8_t)(1u << ch);

    goal_ext = knob_goal_from_deg_set(ks, (int)ch, cur_signed, steps, &goal_abs);
    result_out->goal_abs = goal_abs;
    result_out->goal_ext_raw = knob_pos_signed_to_u16(goal_ext);

    if (!sts_set_torque_ex(&ks->bus, sts_id, 1u, &result_out->torque_err)) {
        return false;
    }

    if (!sts_write_goal_pos_ex(&ks->bus, sts_id, result_out->goal_ext_raw, time_ms, speed,
                               &result_out->goal_wr_err)) {
        return false;
    }
    ks->mode = KNOB_MODE_LOCKED;

    HAL_Delay(8u);
    if (!sts_read_present_pos_ex(&ks->bus, sts_id, &raw_bus, &rd_err)) {
        result_out->read_after_err = rd_err;
    } else {
        result_out->abs_after = knob_pos_store_u16(ks, (int)ch, raw_bus);
        ks->last_abs_raw[ch] = result_out->abs_after;
        ks->last_abs_valid_mask |= (uint8_t)(1u << ch);
    }

    HAL_Delay(200u);
    if (!sts_read_present_pos_ex(&ks->bus, sts_id, &raw_bus, &rd_err)) {
        result_out->read_after_200ms_err = rd_err;
    } else {
        result_out->abs_after_200ms = knob_pos_store_u16(ks, (int)ch, raw_bus);
        ks->last_abs_raw[ch] = result_out->abs_after_200ms;
        ks->last_abs_valid_mask |= (uint8_t)(1u << ch);
    }
    return true;
}
