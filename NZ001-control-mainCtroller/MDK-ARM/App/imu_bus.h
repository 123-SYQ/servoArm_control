#ifndef __IMU_BUS_H
#define __IMU_BUS_H

#include <stdint.h>
#include "stm32f1xx_hal.h"  /* 为了 UART_HandleTypeDef */
#include "imu_wit.h"
#include "imu_mux.h"

#ifdef __cplusplus
extern "C" {
#endif

/* =============================================================================
 * 软串口 log 编译开关（0=不编入固件，默认省 ROM）
 * -----------------------------------------------------------------------------
 * IMU_STREAM_LOG
 *   激活：>log imu 1；>log sensor_warn 1；>log all 1（含 imu 位）。
 *         imu_view 切换需 DBG_CLI_DEV_SENSOR_STREAM=1：>log imu_view quat|acc|gyro|angle
 *   格式：[IMU] raw:0x55=%lu tot=%lu 51=%lu ... view=%c | 0: a/g/e/q=... | 1: ...
 *         [WARN][IMU] ch%u stale: no parser commit for %lums (th=%u)
 *         [WARN][IMU] ch%u link OK (recovered)
 * -----------------------------------------------------------------------------
 * IMU_AXIS_CAL_ENABLE
 *   激活：>dev on → >dev sensor cal start|plan|run|add|finish|abort|quat ...
 *         及轴线自动标定流程（cal auto）。
 *   格式：[CALDBG][FIT|BIN|WIN|VAR]...（imu_bus.c 拟合诊断）
 *         [CALDBG][S%u] parent_q= child_q= rel_pc= ...（dbg_cli.c 采样调试）
 *         [CAL_AUTO] sensor settle|step target|run start|...（dbg_cli.c 自动标定）
 *         [WARN][DEV_CAL_AUTO] aborted slot%u reason=%s
 * ============================================================================= */
#ifndef IMU_STREAM_LOG
#define IMU_STREAM_LOG  0
#endif
#ifndef IMU_AXIS_CAL_ENABLE
#define IMU_AXIS_CAL_ENABLE  0
#endif

/**
 * @brief 实际接入的 IMU 个数（从通道 0 开始连续使用）
 * @note  通道 0~5 为关节/连杆传感器，通道 6 为基座传感器。
 */
#ifndef IMU_USED_CH_NUM
#define IMU_USED_CH_NUM   7U
#endif

#define IMU_JOINT_COUNT  6U
#define IMU_BASE_CH      6U

/**
 * @brief 可配置/可存储零点的传感器端口总数。
 * @note  当前 4051 硬件为 8 路；即使当前只使用 0~5，也预留 6~7 供后续基座或扩展传感器。
 */
#ifndef IMU_SENSOR_PORT_COUNT
#define IMU_SENSOR_PORT_COUNT  IMU_MUX_CH_NUM
#endif

typedef struct {
    float q[4];  /* q0,q1,q2,q3 */
} ImuQuat_t;

typedef enum {
    IMU_PRINT_VIEW_QUAT = 0,  /* q0,q1,q2,q3 */
    IMU_PRINT_VIEW_ACC  = 1,  /* ax,ay,az (g) */
    IMU_PRINT_VIEW_GYRO = 2,  /* gx,gy,gz (dps) */
    IMU_PRINT_VIEW_ANGLE= 3   /* roll,pitch,yaw (deg) */
} ImuPrintView_t;

/** 传感器机体坐标系下与关节轴平行的轴（±X/±Y/±Z），用于重力法加速度投影 */
typedef enum {
    IMU_SENSOR_AXIS_PX = 0,
    IMU_SENSOR_AXIS_NX = 1,
    IMU_SENSOR_AXIS_PY = 2,
    IMU_SENSOR_AXIS_NY = 3,
    IMU_SENSOR_AXIS_PZ = 4,
    IMU_SENSOR_AXIS_NZ = 5,
    IMU_SENSOR_AXIS_INVALID = 0xFFu
} ImuSensorAxisId_t;

typedef struct {
    uint8_t parent_ch;        /* joint0 默认基座 IMU6，其余默认上一节 IMU */
    uint8_t child_ch;         /* 当前关节对应子 IMU */
    uint8_t zero_valid;       /* 1=零点偏置已由 RAM/Flash 标定 */
    uint8_t axis_valid;       /* 1=parent/child 手动轴已配置 */
    int8_t  sign;             /* 关节角方向修正 */
    float   scale;            /* 关节角比例修正 */
    float   raw_per_motor_gain; /* d(IMU raw joint deg) / d(motor raw deg)，home 物理控制方向/比例 */
    uint8_t parent_axis_id;   /* ImuSensorAxisId_t，父 IMU 关节轴 */
    uint8_t child_axis_id;    /* ImuSensorAxisId_t，子 IMU 关节轴 */
    float   axis[3];          /* 兼容：子轴单位向量副本（限位参考等） */
    float   zero_offset_deg;  /* 重力法零点偏置：theta = wrap(raw + zero_offset_deg) */
    ImuQuat_t q_rel_zero;     /* legacy：历史四元数零点字段，仅兼容存量配置 */
} ImuJointCalib_t;

/** zero set 失败诊断位（可组合） */
typedef enum {
    IMU_ZERO_DIAG_NONE             = 0u,
    IMU_ZERO_DIAG_BAD_JOINT        = 1u << 0,
    IMU_ZERO_DIAG_AXIS_NOT_SET     = 1u << 1,
    IMU_ZERO_DIAG_AXIS_ID_INVALID  = 1u << 2,
    IMU_ZERO_DIAG_PARENT_ACC_MISS  = 1u << 3,
    IMU_ZERO_DIAG_CHILD_ACC_MISS   = 1u << 4,
    IMU_ZERO_DIAG_PARENT_ACC_STALE = 1u << 5,
    IMU_ZERO_DIAG_CHILD_ACC_STALE  = 1u << 6,
    IMU_ZERO_DIAG_PARENT_ACC_NORM  = 1u << 7,
    IMU_ZERO_DIAG_CHILD_ACC_NORM   = 1u << 8,
    IMU_ZERO_DIAG_PARENT_GYRO_MISS = 1u << 9,
    IMU_ZERO_DIAG_CHILD_GYRO_MISS  = 1u << 10,
    IMU_ZERO_DIAG_PARENT_GYRO_STALE= 1u << 11,
    IMU_ZERO_DIAG_CHILD_GYRO_STALE = 1u << 12,
    IMU_ZERO_DIAG_PARENT_GYRO_MOVE = 1u << 13,
    IMU_ZERO_DIAG_CHILD_GYRO_MOVE  = 1u << 14,
    IMU_ZERO_DIAG_PARENT_PERP_SMALL= 1u << 15,
    IMU_ZERO_DIAG_CHILD_PERP_SMALL = 1u << 16,
    IMU_ZERO_DIAG_BASIS_FAIL       = 1u << 17
} ImuJointZeroDiagMask_t;

typedef struct {
    uint32_t fail_mask;
    uint32_t stale_ms;
    uint8_t parent_ch;
    uint8_t child_ch;
    uint32_t parent_acc_age_ms;
    uint32_t child_acc_age_ms;
    uint32_t parent_gyro_age_ms;
    uint32_t child_gyro_age_ms;
    float parent_acc_norm_g;
    float child_acc_norm_g;
    float parent_gyro_norm_dps;
    float child_gyro_norm_dps;
    float parent_perp_norm;
    float child_perp_norm;
    float raw_deg;
} ImuJointZeroDiag_t;

/**
 * @brief 每路 IMU 目标采样周期（毫秒）
 * @note  10ms -> 100Hz，这里设置15ms。
 */
#ifndef IMU_POLL_INTERVAL_MS
#define IMU_POLL_INTERVAL_MS   15U
#endif

/**
 * @brief 单次回包超时时间（毫秒）
 * @not e  兼容旧名；本机持续发流时，WAITING 阶段实际使用 IMU_POLL_TRIO_TIMEOUT_MS。
 */
#ifndef IMU_SINGLE_TIMEOUT_MS
#define IMU_SINGLE_TIMEOUT_MS  20U
#endif

/**
 * @brief 切换 4051 后丢弃输入的稳定时间（毫秒）。
 * @note  用于避开通道切换瞬间的半帧/残帧；之后才发送单次回传命令并开始解析。
 */
#ifndef IMU_MUX_SETTLE_MS
#define IMU_MUX_SETTLE_MS  5U
#endif

/**
 * @brief 停留在当前 4051 通道、等待一组 0x51/0x52/0x53/0x59 的最长时间（毫秒）
 * @note  持续发流下应覆盖至少一次完整回传；过短易在切路前错过序列后段的 0x59。
 */
#ifndef IMU_POLL_TRIO_TIMEOUT_MS
#define IMU_POLL_TRIO_TIMEOUT_MS  100U
#endif

/**
 * @brief 上电是否对每路 IMU 写入 RRATE「单次回传」模式（维特写寄存器帧）
 * @note  WT901CM 按 WT9011G4K 说明：FF AA 03 0C 00（寄存器 0x03 低字节 = 0x0C）。
 *        TX 与各传感器单独接线时，必须逐路 ImuMux_Select 后再发，故在 ImuBus_Init 内对 0..IMU_USED_CH_NUM-1 各发一次。
 *        置 0 关闭（保持传感器当前输出速率配置）。
 */
#ifndef IMU_WT901_RRATE_SINGLE_INIT
#define IMU_WT901_RRATE_SINGLE_INIT  1u
#endif

/**
 * @brief 上电是否逐路写 RSW(0x02) 输出内容寄存器。
 * @note  建议开启，避免仅部分传感器被上位机配置过导致 0x59 四元数输出不一致。
 */
#ifndef IMU_WT901_RSW_INIT
#define IMU_WT901_RSW_INIT  1u
#endif

/**
 * @brief RSW(0x02) 输出掩码默认值（手册：bit1=ACC, bit2=GYRO, bit3=ANGLE, bit9=QUATER）。
 * @note  0x020E = bit1|bit2|bit3|bit9；写帧 FF AA 02 0E 02。可在工程宏中覆盖。
 */
#ifndef IMU_WT901_RSW_MASK
#define IMU_WT901_RSW_MASK  0x020Eu
#endif

/**
 * @brief 逐路写寄存器时，相邻命令间隔（毫秒）。
 */
#ifndef IMU_WT901_CFG_CMD_GAP_MS
#define IMU_WT901_CFG_CMD_GAP_MS  20U
#endif

/**
 * @brief 每路写完 RRATE 后等待时间（毫秒），便于传感器处理与发出应答
 */
#ifndef IMU_RRATE_WRITE_POST_MS
#define IMU_RRATE_WRITE_POST_MS  15U
#endif

/**
 * @brief 某路自上次「解析成功并写入 g_imu_all[ch]」以来的时间超过该值则视为断流/过低频（需 IMU_STREAM_LOG 且 DbgLog 打开 SENSOR_WARN 才打印）。
 * @note  默认按 MUX 轮一圈 + trio 窗口 + 裕量估算；路数或周期改了可调大避免误报。
 */
#ifndef IMU_HEALTH_STALE_MS
//#define IMU_HEALTH_STALE_MS  ((uint32_t)(IMU_USED_CH_NUM) * (uint32_t)(IMU_POLL_INTERVAL_MS) + (uint32_t)(IMU_POLL_TRIO_TIMEOUT_MS) + 400U)
#define IMU_HEALTH_STALE_MS 10000U	// 经验值
#endif

/**
 * @brief 滞回（毫秒）：已处于 stale  latch 时，需 age 低至此阈值以下才判 recovered，减少在阈值附近抖动。
 * @note  实际恢复阈值为 max(STALE - HYST, 0)；若 STALE 改得很小，请同步减小 HYST。
 */
#ifndef IMU_HEALTH_HYSTERESIS_MS
#define IMU_HEALTH_HYSTERESIS_MS  40U
#endif

/** 上电后这段时间内不报 IMU 健康告警，避免初始化与 RRATE 配置阶段误报 */
#ifndef IMU_HEALTH_GRACE_MS
#define IMU_HEALTH_GRACE_MS  2500U
#endif

/** 同一路持续异常时，重复 [WARN][IMU] 的最小间隔（毫秒） */
#ifndef IMU_HEALTH_WARN_REPEAT_MS
#define IMU_HEALTH_WARN_REPEAT_MS  2000U
#endif

/**
 * @brief 多路 IMU 数据快照数组。
 * @note  下标 0~IMU_USED_CH_NUM-1 有效。
 */
extern ImuWitData g_imu_all[IMU_MUX_CH_NUM];

/**
 * @brief  IMU 总线初始化。
 * @param  huart  用于与 IMU 通讯的硬件串口句柄（例如 &huart2）
 * @note   内部会：
 *         - 调用 ImuMux_Init() 初始化 4051
 *         - 若 IMU_WT901_RSW_INIT 非 0：逐路写 RSW(0x02) 输出内容并 SAVE
 *         - 若 IMU_WT901_RRATE_SINGLE_INIT 非 0：逐路发送 WT901CM 单次回传写指令
 *         - 初始化 WIT 解析器
 *         - 清空 g_imu_all[]
 */
void ImuBus_Init(UART_HandleTypeDef *huart);

/**
 * @brief  IMU 轮询状态机，需在 main 循环中周期调用。
 * @param  now_ms  当前毫秒数（HAL_GetTick()）
 * @note   按 IMU_POLL_INTERVAL_MS 依次轮询：切换 4051 → 丢弃 IMU_MUX_SETTLE_MS 内残帧 →（可选发 FF AA 27）→
 *         在本路窗口内收齐 0x51/0x52/0x53/0x59 后提交快照；超时不提交部分快照。
 */
void ImuBus_Service(uint32_t now_ms);

/**
 * @brief  串口收到 1 字节 IMU 数据时调用（在 HAL_UART_RxCpltCallback 中转调）。
 * @param  byte 新收到的 1 字节
 * @note   送入 WIT parser。仅在 WAITING 且当前活动通道与轮询目标一致时接收；
 *         同一窗口收齐 0x51/0x52/0x53/0x59 后刷新快照并结束本窗口，避免切换残帧写入错误槽位。
 */
void ImuBus_OnRxByte(uint8_t byte);

/**
 * @brief  获取某一路 IMU 的最新数据指针（只读）。
 * @param  ch  通道号 0~IMU_USED_CH_NUM-1
 * @return 指向 ImuWitData 的指针；如果 ch 超出范围则返回 NULL。
 */
const ImuWitData *ImuBus_GetImu(uint8_t ch);

/**
 * @brief  返回当前配置下使用的 IMU 通道数量。
 */
uint8_t ImuBus_GetUsedChannelNum(void);

/** 返回可保存零点的传感器端口总数（当前为 4051 的 8 路）。 */
uint8_t ImuBus_GetSensorPortCount(void);

uint8_t ImuBus_GetQuat(uint8_t ch, ImuQuat_t *out, uint32_t *ts_ms);
uint8_t ImuBus_QuatIsFresh(uint8_t ch, uint32_t now_ms, uint32_t stale_ms);
void ImuBus_SetPrintView(uint8_t view);
uint8_t ImuBus_GetPrintView(void);
uint8_t ImuBus_GetJointCalib(uint8_t joint, ImuJointCalib_t *out);
uint8_t ImuBus_SetJointCalib(uint8_t joint, const ImuJointCalib_t *calib);
uint8_t ImuBus_GetJointGravityRaw(uint8_t joint, uint32_t now_ms, uint32_t stale_ms, float *raw_deg);
uint8_t ImuBus_DiagnoseJointZero(uint8_t joint, uint32_t now_ms, ImuJointZeroDiag_t *diag_out);
uint8_t ImuBus_CaptureJointZero(uint8_t joint, ImuJointCalib_t *out);
uint8_t ImuBus_GetJointAngle(uint8_t joint, uint32_t now_ms, uint32_t stale_ms, float *angle_deg);

uint8_t ImuBus_SensorAxisIdIsValid(uint8_t axis_id);
uint8_t ImuBus_SensorAxisIdToUnit(uint8_t axis_id, float out[3]);
const char *ImuBus_SensorAxisIdName(uint8_t axis_id);
/** 解析 +x/-x/+y/-y/+z/-z 或 x/y/z（默认正轴） */
uint8_t ImuBus_ParseSensorAxisToken(const char *tok, uint8_t *axis_id_out);
uint8_t ImuBus_GetJointParentAxisUnit(uint8_t joint, float out[3]);
uint8_t ImuBus_GetJointChildAxisUnit(uint8_t joint, float out[3]);
/** 写入父子轴 ID，同步 axis[3] 为子轴单位向量并置 axis_valid */
uint8_t ImuBus_SetJointSensorAxes(uint8_t joint, uint8_t parent_axis_id, uint8_t child_axis_id);

#if IMU_AXIS_CAL_ENABLE
/** 关节轴算法标定（阶段 A+B）：多姿态 delta 样本估计 axis，sign/scale 不变 */
#ifndef IMU_AXIS_CAL_MAX_SAMPLES
#define IMU_AXIS_CAL_MAX_SAMPLES  20u
#endif
#ifndef IMU_AXIS_CAL_MIN_SAMPLES
#define IMU_AXIS_CAL_MIN_SAMPLES  3u
#endif

uint8_t ImuBus_AxisCalBegin(uint8_t joint, uint8_t max_samples);
void    ImuBus_AxisCalAbort(void);
uint8_t ImuBus_AxisCalIsActive(void);
uint8_t ImuBus_AxisCalGetCount(void);
uint8_t ImuBus_AxisCalGetMaxSamples(void);
uint8_t ImuBus_AxisCalGetJoint(void);
uint8_t ImuBus_AxisCalAddSample(uint8_t joint,
                                uint32_t now_ms,
                                uint32_t stale_ms,
                                float motor_deg,
                                uint8_t motor_valid);
/** @param max_tilt_deg_out 兼容输出：最终融合局部轴的最大轴间离散角（deg） */
uint8_t ImuBus_AxisCalFinish(uint8_t joint, float *max_tilt_deg_out);
uint8_t ImuBus_AxisCalGetSampleDebug(uint8_t idx,
                                     ImuQuat_t *parent_q,
                                     ImuQuat_t *child_q,
                                     ImuQuat_t *rel_pc,
                                     ImuQuat_t *delta_pc_left,
                                     ImuQuat_t *delta_pc_right,
                                     ImuQuat_t *rel_cp,
                                     ImuQuat_t *delta_cp_left,
                                     ImuQuat_t *delta_cp_right);
uint8_t ImuBus_AxisCalGetSampleTiming(uint8_t idx,
                                      uint32_t *sample_ms,
                                      uint32_t *parent_ts_ms,
                                      uint32_t *child_ts_ms);
/** 输出基于 pair 的分桶/分窗质量分析（用于采样诊断） */
void ImuBus_AxisCalPrintVariantReport(void);
/** 最近一次 AxisCalFinish 成功后的融合结果（会话 Abort 后仍可读） */
uint8_t ImuBus_AxisCalGetLastFit(float axis[3],
                                 float *spread_max_deg,
                                 uint8_t *quality_grade);
#endif /* IMU_AXIS_CAL_ENABLE */

void ImuBus_ResetJointCalibsDefault(void);
uint8_t ImuBus_GetAllJointCalibs(ImuJointCalib_t calibs[IMU_JOINT_COUNT]);
uint8_t ImuBus_JointCalibsLoadedFromFlash(void);
uint8_t ImuBus_JointAxisReady(uint8_t joint);
uint8_t ImuBus_JointZeroReady(uint8_t joint);
uint8_t ImuBus_JointHomingReady(uint8_t joint);

/**
 * @brief  软串口输出一行 IMU：原始统计 + IMU_USED_CH_NUM 路固定宽角度（快照）。
 * @param  now_ms  两次打印最小间隔 IMU_PRINT_INTERVAL_MS；每到间隔即打一行，缺路角度用占位符，不因等齐各路而推迟。
 * @note  IMU_STREAM_LOG=0 时为空操作。
 */
void ImuBus_PrintFrame(uint32_t now_ms);

/**
 * @brief IMU 数据流健康检查：在曾有成功解析的通道上监测「过久无新提交」，可选打印 [WARN][IMU]（需 IMU_STREAM_LOG 且 DbgLog 打开 DBG_LOG_SENSOR_WARN）。
 * @param now_ms 保留与主循环一致；内部比较统一用 HAL_GetTick()，避免与 ISR commit 时间戳比较时出现无符号下溢假年龄。
 * @note 需在 main 循环中与 ImuBus_Service 同频调用；未接或未成功过的通道不报 stale（避免空脚误报）。IMU_STREAM_LOG=0 时为空操作。
 */
void ImuBus_HealthService(uint32_t now_ms);

#ifdef __cplusplus
}
#endif

#endif /* __IMU_BUS_H */
