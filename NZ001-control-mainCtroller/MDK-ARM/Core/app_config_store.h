#ifndef APP_CONFIG_STORE_H
#define APP_CONFIG_STORE_H

#include <stdint.h>
#include "imu_bus.h"

#ifdef __cplusplus
extern "C" {
#endif

#define APP_CFG_SAVE_ZERO  0x01u
#define APP_CFG_SAVE_AXIS  0x02u
#define APP_CFG_SAVE_ALL   (APP_CFG_SAVE_ZERO | APP_CFG_SAVE_AXIS)

uint8_t AppConfig_LoadJointCalibs(ImuJointCalib_t calibs[IMU_JOINT_COUNT]);
/** 全量写入 RAM 中的 joint calib（兼容旧接口） */
uint8_t AppConfig_SaveJointCalibs(const ImuJointCalib_t calibs[IMU_JOINT_COUNT]);
/** 按掩码合并写入：仅更新 zero 和/或 axis 字段，其余保留 Flash 上一版 */
uint8_t AppConfig_SaveJointCalibFields(const ImuJointCalib_t calibs[IMU_JOINT_COUNT],
                                       uint8_t save_mask);

#ifdef __cplusplus
}
#endif

#endif /* APP_CONFIG_STORE_H */
