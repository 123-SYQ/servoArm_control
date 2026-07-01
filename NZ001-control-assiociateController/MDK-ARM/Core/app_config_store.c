#include "app_config_store.h"

#include "stm32f1xx_hal.h"
#include <string.h>

#ifndef FLASH_BASE
#define FLASH_BASE 0x08000000u
#endif

#define APP_CONFIG_MAGIC       0x47464341u  /* 'ACFG' */
#define APP_CONFIG_VERSION     7u
#define APP_CONFIG_JOINT_COUNT 6u

typedef struct {
    uint8_t parent_ch;
    uint8_t child_ch;
    uint8_t zero_valid;
    uint8_t axis_valid;
    int8_t  sign;
    uint8_t parent_axis_id;
    uint8_t child_axis_id;
    uint8_t reserved0;
    float   scale;
    float   raw_per_motor_gain;
    float   axis[3];
    float   zero_offset_deg;
    float   q_rel_zero[4];
} app_joint_calib_t;

typedef struct {
    uint32_t magic;
    uint16_t version;
    uint16_t size;
    uint32_t seq;
    MotorModeProfile_t motor_profiles[MOTOR_MODE_PROFILE_COUNT];
    app_joint_calib_t joint_calibs[APP_CONFIG_JOINT_COUNT];
    AppSoftLimitJointCfg soft_limits[APP_CONFIG_JOINT_COUNT];
    uint32_t crc32;
} app_config_record_t;

static uint16_t app_flash_size_kb(void)
{
    uint16_t kb = *((uint16_t *)0x1FFFF7E0);
    if (kb < 16u || kb > 512u) {
        kb = 128u;
    }
    return kb;
}

static uint32_t app_flash_page_size(void)
{
    return (app_flash_size_kb() <= 128u) ? 1024u : 2048u;
}

static uint32_t app_config_page_addr(uint8_t idx)
{
    uint32_t size = (uint32_t)app_flash_size_kb() * 1024u;
    uint32_t page = app_flash_page_size();

    if (size < (page * 3u)) {
        return 0u;
    }

    return FLASH_BASE + size - (uint32_t)(3u - idx) * page;
}

static uint32_t app_crc32_update(uint32_t crc, uint8_t data)
{
    crc ^= data;
    for (uint8_t i = 0u; i < 8u; i++) {
        if ((crc & 1u) != 0u) {
            crc = (crc >> 1) ^ 0xEDB88320u;
        } else {
            crc >>= 1;
        }
    }
    return crc;
}

static uint32_t app_crc32_calc(const void *buf, uint32_t len)
{
    const uint8_t *p = (const uint8_t *)buf;
    uint32_t crc = 0xFFFFFFFFu;
    for (uint32_t i = 0u; i < len; i++) {
        crc = app_crc32_update(crc, p[i]);
    }
    return ~crc;
}

static uint32_t app_record_crc(const app_config_record_t *rec)
{
    return app_crc32_calc(rec, (uint32_t)(sizeof(app_config_record_t) - sizeof(uint32_t)));
}

static uint8_t app_record_is_valid(const app_config_record_t *rec)
{
    if (rec == NULL) {
        return 0u;
    }
    if (rec->magic != APP_CONFIG_MAGIC ||
        rec->version != (uint16_t)APP_CONFIG_VERSION ||
        rec->size != (uint16_t)sizeof(app_config_record_t)) {
        return 0u;
    }
    return (rec->crc32 == app_record_crc(rec)) ? 1u : 0u;
}

static const app_config_record_t *app_record_ptr(uint8_t idx)
{
    uint32_t addr = app_config_page_addr(idx);
    if (addr == 0u) {
        return NULL;
    }
    return (const app_config_record_t *)addr;
}

static uint8_t app_page_valid_any(uint8_t idx, uint32_t *seq)
{
    const app_config_record_t *r = app_record_ptr(idx);
    if (app_record_is_valid(r) != 0u) {
        if (seq != NULL) {
            *seq = r->seq;
        }
        return 1u;
    }
    return 0u;
}

static uint8_t app_choose_save_page(uint32_t *next_seq)
{
    uint32_t seq_a = 0u;
    uint32_t seq_b = 0u;
    uint8_t va = app_page_valid_any(0u, &seq_a);
    uint8_t vb = app_page_valid_any(1u, &seq_b);

    if (next_seq != NULL) {
        *next_seq = 1u;
    }

    if (va != 0u && vb != 0u) {
        if (seq_a >= seq_b) {
            if (next_seq != NULL) {
                *next_seq = seq_a + 1u;
            }
            return 1u;
        }
        if (next_seq != NULL) {
            *next_seq = seq_b + 1u;
        }
        return 0u;
    }
    if (va != 0u) {
        if (next_seq != NULL) {
            *next_seq = seq_a + 1u;
        }
        return 1u;
    }
    if (vb != 0u) {
        if (next_seq != NULL) {
            *next_seq = seq_b + 1u;
        }
        return 0u;
    }
    return 0u;
}

static uint8_t app_flash_write_record(uint32_t addr, const app_config_record_t *rec)
{
    if (addr == 0u || rec == NULL) {
        return 0u;
    }

    HAL_FLASH_Unlock();

#ifdef FLASH_FLAG_EOP
    {
        uint32_t flags = FLASH_FLAG_EOP;
#ifdef FLASH_FLAG_PGERR
        flags |= FLASH_FLAG_PGERR;
#endif
#ifdef FLASH_FLAG_WRPERR
        flags |= FLASH_FLAG_WRPERR;
#endif
#ifdef FLASH_FLAG_WRPRTERR
        flags |= FLASH_FLAG_WRPRTERR;
#endif
#ifdef FLASH_FLAG_OPERR
        flags |= FLASH_FLAG_OPERR;
#endif
        __HAL_FLASH_CLEAR_FLAG(flags);
    }
#endif

    FLASH_EraseInitTypeDef erase;
    uint32_t page_error = 0u;
    memset(&erase, 0, sizeof(erase));
    erase.TypeErase = FLASH_TYPEERASE_PAGES;
    erase.PageAddress = addr;
    erase.NbPages = 1u;

    if (HAL_FLASHEx_Erase(&erase, &page_error) != HAL_OK) {
        HAL_FLASH_Lock();
        return 0u;
    }

    const uint16_t *src = (const uint16_t *)rec;
    uint32_t hw_cnt = (uint32_t)(sizeof(app_config_record_t) / 2u);
    for (uint32_t i = 0u; i < hw_cnt; i++) {
        if (HAL_FLASH_Program(FLASH_TYPEPROGRAM_HALFWORD,
                              addr + (i * 2u),
                              src[i]) != HAL_OK) {
            HAL_FLASH_Lock();
            return 0u;
        }
    }

    HAL_FLASH_Lock();
    return 1u;
}

static void app_merge_joint_calib_fields(app_joint_calib_t *dst,
                                         const AppJointCalibCfg *ram,
                                         uint8_t save_mask)
{
    if (dst == NULL || ram == NULL) {
        return;
    }

    dst->parent_ch = ram->parent_ch;
    dst->child_ch = ram->child_ch;

    if ((save_mask & APP_CFG_SAVE_ZERO) != 0u) {
        dst->zero_valid = ram->zero_valid;
        dst->zero_offset_deg = ram->zero_offset_deg;
        dst->q_rel_zero[0] = ram->q_rel_zero[0];
        dst->q_rel_zero[1] = ram->q_rel_zero[1];
        dst->q_rel_zero[2] = ram->q_rel_zero[2];
        dst->q_rel_zero[3] = ram->q_rel_zero[3];
    }
    if ((save_mask & APP_CFG_SAVE_AXIS) != 0u) {
        dst->axis_valid = ram->axis_valid;
        dst->parent_axis_id = ram->parent_axis_id;
        dst->child_axis_id = ram->child_axis_id;
        dst->axis[0] = ram->axis[0];
        dst->axis[1] = ram->axis[1];
        dst->axis[2] = ram->axis[2];
        dst->sign = ram->sign;
        dst->scale = ram->scale;
        dst->raw_per_motor_gain = ram->raw_per_motor_gain;
        dst->zero_valid = ram->zero_valid;
        dst->zero_offset_deg = ram->zero_offset_deg;
        dst->q_rel_zero[0] = ram->q_rel_zero[0];
        dst->q_rel_zero[1] = ram->q_rel_zero[1];
        dst->q_rel_zero[2] = ram->q_rel_zero[2];
        dst->q_rel_zero[3] = ram->q_rel_zero[3];
    }
}

static const app_config_record_t *app_best_record(void)
{
    const app_config_record_t *a = app_record_ptr(0u);
    const app_config_record_t *b = app_record_ptr(1u);
    uint8_t va = app_record_is_valid(a);
    uint8_t vb = app_record_is_valid(b);

    if (va == 0u && vb == 0u) {
        return NULL;
    }
    if (va != 0u && vb != 0u) {
        return (a->seq >= b->seq) ? a : b;
    }
    return (va != 0u) ? a : b;
}

uint8_t AppConfig_LoadMotorProfiles(MotorModeProfile_t profiles[MOTOR_MODE_PROFILE_COUNT])
{
    const app_config_record_t *best;

    if (profiles == NULL) {
        return 0u;
    }

    best = app_best_record();
    if (best == NULL) {
        return 0u;
    }

    memcpy(profiles, best->motor_profiles, sizeof(best->motor_profiles));
    return 1u;
}

uint8_t AppConfig_SaveMotorProfiles(const MotorModeProfile_t profiles[MOTOR_MODE_PROFILE_COUNT])
{
    app_config_record_t rec;
    uint32_t next_seq = 1u;
    uint8_t dst_idx;
    const app_config_record_t *prev;

    if (profiles == NULL) {
        return 0u;
    }

    dst_idx = app_choose_save_page(&next_seq);
    prev = app_best_record();

    memset(&rec, 0, sizeof(rec));
    rec.magic = APP_CONFIG_MAGIC;
    rec.version = (uint16_t)APP_CONFIG_VERSION;
    rec.size = (uint16_t)sizeof(app_config_record_t);
    rec.seq = next_seq;
    if (prev != NULL) {
        memcpy(rec.joint_calibs, prev->joint_calibs, sizeof(rec.joint_calibs));
    }
    memcpy(rec.motor_profiles, profiles, sizeof(rec.motor_profiles));
    if (prev != NULL) {
        memcpy(rec.soft_limits, prev->soft_limits, sizeof(rec.soft_limits));
    }
    rec.crc32 = app_record_crc(&rec);

    return app_flash_write_record(app_config_page_addr(dst_idx), &rec);
}

uint8_t AppConfig_LoadSoftLimitConfig(AppSoftLimitJointCfg cfg[6])
{
    const app_config_record_t *best;

    if (cfg == NULL) {
        return 0u;
    }

    best = app_best_record();
    if (best == NULL) {
        return 0u;
    }

    memcpy(cfg, best->soft_limits, sizeof(best->soft_limits));
    return 1u;
}

uint8_t AppConfig_SaveSoftLimitConfig(const AppSoftLimitJointCfg cfg[6])
{
    app_config_record_t rec;
    uint32_t next_seq = 1u;
    uint8_t dst_idx;
    const app_config_record_t *prev;

    if (cfg == NULL) {
        return 0u;
    }

    dst_idx = app_choose_save_page(&next_seq);
    prev = app_best_record();

    memset(&rec, 0, sizeof(rec));
    rec.magic = APP_CONFIG_MAGIC;
    rec.version = (uint16_t)APP_CONFIG_VERSION;
    rec.size = (uint16_t)sizeof(app_config_record_t);
    rec.seq = next_seq;
    if (prev != NULL) {
        memcpy(rec.joint_calibs, prev->joint_calibs, sizeof(rec.joint_calibs));
        memcpy(rec.motor_profiles, prev->motor_profiles, sizeof(rec.motor_profiles));
    }
    memcpy(rec.soft_limits, cfg, sizeof(rec.soft_limits));
    rec.crc32 = app_record_crc(&rec);

    return app_flash_write_record(app_config_page_addr(dst_idx), &rec);
}

uint8_t AppConfig_LoadJointCalibConfig(AppJointCalibCfg cfg[6])
{
    const app_config_record_t *best;

    if (cfg == NULL) {
        return 0u;
    }

    best = app_best_record();
    if (best == NULL) {
        return 0u;
    }

    memcpy(cfg, best->joint_calibs, sizeof(best->joint_calibs));
    return 1u;
}

uint8_t AppConfig_SaveJointCalibConfig(const AppJointCalibCfg cfg[6], uint8_t save_mask)
{
    app_config_record_t rec;
    uint32_t next_seq = 1u;
    uint8_t dst_idx;
    const app_config_record_t *prev;

    if (cfg == NULL || save_mask == 0u) {
        return 0u;
    }

    dst_idx = app_choose_save_page(&next_seq);
    prev = app_best_record();

    memset(&rec, 0, sizeof(rec));
    rec.magic = APP_CONFIG_MAGIC;
    rec.version = (uint16_t)APP_CONFIG_VERSION;
    rec.size = (uint16_t)sizeof(app_config_record_t);
    rec.seq = next_seq;

    if (prev != NULL) {
        memcpy(rec.motor_profiles, prev->motor_profiles, sizeof(rec.motor_profiles));
        memcpy(rec.soft_limits, prev->soft_limits, sizeof(rec.soft_limits));
        memcpy(rec.joint_calibs, prev->joint_calibs, sizeof(rec.joint_calibs));
    }

    if (save_mask == APP_CFG_SAVE_ALL) {
        memcpy(rec.joint_calibs, cfg, sizeof(rec.joint_calibs));
    } else {
        for (uint8_t i = 0u; i < (uint8_t)APP_CONFIG_JOINT_COUNT; i++) {
            app_merge_joint_calib_fields(&rec.joint_calibs[i], &cfg[i], save_mask);
        }
    }

    rec.crc32 = app_record_crc(&rec);
    return app_flash_write_record(app_config_page_addr(dst_idx), &rec);
}
