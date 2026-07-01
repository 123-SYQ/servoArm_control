#ifndef APP_CONFIG_STORE_H
#define APP_CONFIG_STORE_H

#include <stdint.h>
#include "motor_bus_ctrl.h"

#ifdef __cplusplus
extern "C" {
#endif

uint8_t AppConfig_LoadMotorProfiles(MotorModeProfile_t profiles[MOTOR_MODE_PROFILE_COUNT]);
uint8_t AppConfig_SaveMotorProfiles(const MotorModeProfile_t profiles[MOTOR_MODE_PROFILE_COUNT]);

typedef struct {
    uint8_t enabled;
    uint8_t ref_valid;
    uint8_t reserved[2];
    float min_deg;
    float max_deg;
    float ref_zero_deg;
    float ref_axis[3];
} AppSoftLimitJointCfg;

#define APP_CFG_SAVE_ZERO  0x01u
#define APP_CFG_SAVE_AXIS  0x02u
#define APP_CFG_SAVE_ALL   (APP_CFG_SAVE_ZERO | APP_CFG_SAVE_AXIS)

typedef struct {
    uint8_t parent_ch;
    uint8_t child_ch;
    uint8_t zero_valid;
    uint8_t axis_valid;
    int8_t  sign;
    uint8_t parent_axis_id;
    uint8_t child_axis_id;
    uint8_t reserved0;
    float scale;
    float raw_per_motor_gain;
    float axis[3];
    float zero_offset_deg;
    float q_rel_zero[4];
} AppJointCalibCfg;

uint8_t AppConfig_LoadSoftLimitConfig(AppSoftLimitJointCfg cfg[6]);
uint8_t AppConfig_SaveSoftLimitConfig(const AppSoftLimitJointCfg cfg[6]);
uint8_t AppConfig_LoadJointCalibConfig(AppJointCalibCfg cfg[6]);
uint8_t AppConfig_SaveJointCalibConfig(const AppJointCalibCfg cfg[6], uint8_t save_mask);

#ifdef __cplusplus
}
#endif

#endif /* APP_CONFIG_STORE_H */
