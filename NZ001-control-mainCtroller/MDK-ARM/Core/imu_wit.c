/**
 * @file imu_wit.c
 * @brief WIT IMU 协议解析：帧结构 0x55 + type + 4×int16 + sum，支持 0x51/0x52/0x53/0x59(四元数)
 */
#include "imu_wit.h"
#include "stm32f1xx_hal.h"


/* 调试：统计各帧类型 (0x51/0x52/0x53 等) 出现次数，可按需打印排查通讯 */
uint32_t g_imu_type_cnt[256] = {0};


void WitParser_Init(WitParser *p)
{
    if (!p) return;
    p->idx = 0;
}

/**
 * @brief 按字节喂入，解析 WIT 帧。
 * @return 1=解析到完整一帧并填充 out，0=尚未凑够
 */
uint8_t WitParser_Push(WitParser *p, uint8_t byte, WitFrame *out)
{
    uint8_t i;
    uint8_t sum = 0;

    if (!p || !out) return 0;

    if (p->idx == 0) {
        /* 等待帧头 0x55 */
        if (byte != 0x55) {
            return 0;
        }
        p->buf[p->idx++] = byte;
        return 0;
    }

    p->buf[p->idx++] = byte;

    if (p->idx < 11) {
        return 0;   /* 未凑够 11 字节 */
    }

    /* 已经有 11 字节：buf[0..10] */
    for (i = 0; i < 10; i++) {
        sum += p->buf[i];
    }
    if (sum != p->buf[10]) {
        /* 校验失败：丢弃本帧，重置 parser 等待下一帧头 0x55 */
        p->idx = 0;
        return 0;
    }

    /* 校验 OK，解析 */
    out->type = p->buf[1];
    for (i = 0; i < 4; i++) {
        uint8_t lo = p->buf[2 + 2*i];
        uint8_t hi = p->buf[3 + 2*i];
        out->data[i] = (int16_t)((hi << 8) | lo);
    }

    /* 准备下一帧 */
    p->idx = 0;
    return 1;
}



void ImuWit_UpdateFromFrame(ImuWitData *imu, const WitFrame *f, uint32_t now_ms)
{
    if (!imu || !f) return;

    g_imu_type_cnt[f->type]++;

    switch (f->type) {
    case 0x51:  /* WIT 加速度 + 温度 */
        imu->acc_g[0] = acc_raw_to_g(f->data[0]);
        imu->acc_g[1] = acc_raw_to_g(f->data[1]);
        imu->acc_g[2] = acc_raw_to_g(f->data[2]);
        imu->ts_acc_ms = now_ms;
        break;

    case 0x52:  /* WIT 角速度 + 温度 */
        imu->gyro_dps[0] = gyro_raw_to_dps(f->data[0]);
        imu->gyro_dps[1] = gyro_raw_to_dps(f->data[1]);
        imu->gyro_dps[2] = gyro_raw_to_dps(f->data[2]);
        imu->ts_gyro_ms = now_ms;
        break;

    case 0x53:  /* WIT 欧拉角 + 温度 */
        imu->angle_deg[0] = angle_raw_to_deg(f->data[0]);
        imu->angle_deg[1] = angle_raw_to_deg(f->data[1]);
        imu->angle_deg[2] = angle_raw_to_deg(f->data[2]);
        imu->ts_angle_ms = now_ms;
        break;
    case 0x59:  /* WIT 四元数 q0,q1,q2,q3 */
        imu->quat[0] = quat_raw_to_unit(f->data[0]);
        imu->quat[1] = quat_raw_to_unit(f->data[1]);
        imu->quat[2] = quat_raw_to_unit(f->data[2]);
        imu->quat[3] = quat_raw_to_unit(f->data[3]);
        imu->ts_quat_ms = now_ms;
        break;
    default:
        break;
    }
}
