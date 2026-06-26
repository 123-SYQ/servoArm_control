#include "app_config_store.h"

#include "proto_motor_master.h"

#include <string.h>

#ifndef APP_CONFIG_FETCH_TIMEOUT_MS
#define APP_CONFIG_FETCH_TIMEOUT_MS  220u
#endif

static void joint_calib_from_payload(ImuJointCalib_t *dst, const Nz001ImuCalibPayload *src)
{
    if (dst == NULL || src == NULL) {
        return;
    }

    memset(dst, 0, sizeof(*dst));
    dst->parent_ch = src->parent_ch;
    dst->child_ch = src->child_ch;
    dst->zero_valid = src->zero_valid;
    dst->axis_valid = src->axis_valid;
    dst->sign = src->sign;
    dst->parent_axis_id = src->parent_axis_id;
    dst->child_axis_id = src->child_axis_id;
    dst->scale = src->scale;
    dst->raw_per_motor_gain = src->raw_per_motor_gain;
    dst->axis[0] = src->axis[0];
    dst->axis[1] = src->axis[1];
    dst->axis[2] = src->axis[2];
    dst->zero_offset_deg = src->zero_offset_deg;
    dst->q_rel_zero.q[0] = src->q_rel_zero[0];
    dst->q_rel_zero.q[1] = src->q_rel_zero[1];
    dst->q_rel_zero.q[2] = src->q_rel_zero[2];
    dst->q_rel_zero.q[3] = src->q_rel_zero[3];
}

static void joint_calib_to_payload(Nz001ImuCalibPayload *dst, uint8_t joint, const ImuJointCalib_t *src)
{
    if (dst == NULL || src == NULL) {
        return;
    }

    memset(dst, 0, sizeof(*dst));
    dst->joint = joint;
    dst->parent_ch = src->parent_ch;
    dst->child_ch = src->child_ch;
    dst->zero_valid = src->zero_valid;
    dst->axis_valid = src->axis_valid;
    dst->sign = src->sign;
    dst->parent_axis_id = src->parent_axis_id;
    dst->child_axis_id = src->child_axis_id;
    dst->scale = src->scale;
    dst->raw_per_motor_gain = src->raw_per_motor_gain;
    dst->axis[0] = src->axis[0];
    dst->axis[1] = src->axis[1];
    dst->axis[2] = src->axis[2];
    dst->zero_offset_deg = src->zero_offset_deg;
    dst->q_rel_zero[0] = src->q_rel_zero.q[0];
    dst->q_rel_zero[1] = src->q_rel_zero.q[1];
    dst->q_rel_zero[2] = src->q_rel_zero.q[2];
    dst->q_rel_zero[3] = src->q_rel_zero.q[3];
}

uint8_t AppConfig_LoadJointCalibs(ImuJointCalib_t calibs[IMU_JOINT_COUNT])
{
    uint8_t i;

    if (calibs == NULL) {
        return 0u;
    }

    for (i = 0u; i < (uint8_t)IMU_JOINT_COUNT; i++) {
        Nz001ImuCalibPayload payload;
        if (ProtoMotor_MasterFetchImuCalib(i, APP_CONFIG_FETCH_TIMEOUT_MS, &payload) == 0u) {
            return 0u;
        }
        joint_calib_from_payload(&calibs[i], &payload);
    }
    return 1u;
}

uint8_t AppConfig_SaveJointCalibs(const ImuJointCalib_t calibs[IMU_JOINT_COUNT])
{
    return AppConfig_SaveJointCalibFields(calibs, APP_CFG_SAVE_ALL);
}

uint8_t AppConfig_SaveJointCalibFields(const ImuJointCalib_t calibs[IMU_JOINT_COUNT],
                                       uint8_t save_mask)
{
    uint8_t i;

    if (calibs == NULL || save_mask == 0u) {
        return 0u;
    }

    for (i = 0u; i < (uint8_t)IMU_JOINT_COUNT; i++) {
        Nz001ImuCalibPayload payload;
        joint_calib_to_payload(&payload, i, &calibs[i]);
        if (ProtoMotor_MasterImuCalibSet(i, &payload) == 0u) {
            return 0u;
        }
    }

    return ProtoMotor_MasterImuCalibSave(save_mask);
}
