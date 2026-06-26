#include "stm32f1xx_hal.h"
#include "sts_bus.h"
#include <stdint.h>
#include <stdbool.h>

#ifdef __cplusplus
extern "C" {
#endif

#define KNOB_SERVO_N   6
#define KNOB_POS_MOD   4096u   // 基准单圈 12bit

// 命令/读数的特殊值
#define KNOB_REL_SKIP        0xFFFFu       // 写入时跳过该通道；读出时表示离线
                                           // 用于 knob_locked_write_deg_signed_x100 / knob_manual_read_rel_deg_signed_x100 的离线/跳过标记
#define KNOB_DEG_SKIP        0x7FFFFFFF    // deg_x100 命令跳过该通道

// 边界吸附阈值（单位：编码器计数，4096/圈）
// 16 -> 约 1.4°；32 -> 约 2.8°；建议先用 16 或 32
#ifndef KNOB_WRAP_SNAP_THR
#define KNOB_WRAP_SNAP_THR   16u
#endif

/* 角度换算：1 圈 = 4096 步 = 360°（x100 定点） */
#define KNOB_DEG_X100_LIMIT      18000  /* 单圈读数/rel 换算 ±180° */
#define KNOB_DEG_X100_SET_LIMIT  72000  /* >knob set 允许 ±720° */

typedef enum {
    KNOB_MODE_MANUAL = 0,  // 扭矩关：人拧；我们读位置当电位器
    KNOB_MODE_LOCKED = 1,  // 扭矩开：跟随保持，阻止用户拧
} knob_mode_t;

// 注意：不要依赖 struct 末尾减2字节来算 CRC（编译器可能会对齐填充）。
// CRC 统一用 offsetof(knob_zero_store_t, crc_xor) 计算。
typedef struct {
    uint32_t magic;
    uint16_t zero_raw[KNOB_SERVO_N];
    uint16_t crc_xor;
} knob_zero_store_t;

typedef struct {
    sts_bus_t bus;
    uint8_t ids[KNOB_SERVO_N];
    uint8_t phase_multi_mask; // bit0..5：0x12 BIT4=1 大角度反馈
    knob_mode_t mode;
    knob_zero_store_t zero;
	  uint8_t online_mask; // bit0..bit5 对应 1..6 是否在线
    uint16_t last_abs_raw[KNOB_SERVO_N];   // 最近绝对位置（单圈 mod4096；多圈为 int16 原值）
    uint8_t  last_abs_valid_mask;          // 哪些 last_abs_raw 有效
} knob_servo_t;

// 初始化（传入 USART3 句柄，和 MX_USART3_UART_Init 供 force_polling 用）
void  knob_servo_init(knob_servo_t *ks, UART_HandleTypeDef *huart3, void (*mx_u3_init)(void));

// 扫描在线（返回在线数量）
uint8_t knob_servo_scan(knob_servo_t *ks, uint8_t id_min, uint8_t id_max);

// ===== 产线/配置：设置舵机 ID =====
// 仅适用于“总线上只有一颗舵机”的场景（广播写无回包）。
// 若你不确定总线上是否只有一颗舵机，请用 knob_set_id_known。
bool  knob_set_id_one_by_broadcast(knob_servo_t *ks, uint8_t new_id, bool lock_back);

// 已知旧 ID 时设置新 ID（更稳妥：可读回/可 ping 验证）。
bool  knob_set_id_known(knob_servo_t *ks, uint8_t old_id, uint8_t new_id, bool lock_back);

// 零点（存 STM32 Flash 最后一页）
bool  knob_zero_load(knob_servo_t *ks);
bool  knob_zero_save(knob_servo_t *ks);
bool  knob_zero_calibrate_now(knob_servo_t *ks);  // 读取当前 6 个舵机位置作为 12点零点并保存

// 模式切换
void  knob_set_mode(knob_servo_t *ks, knob_mode_t mode);

// 手动模式：读取 6 个旋钮“相对零点”的 raw（0..4095）
bool  knob_manual_read_rel(knob_servo_t *ks, uint16_t rel_out[KNOB_SERVO_N]);

// 锁定模式：写入 6 个旋钮“相对零点”的 raw（0..4095），同步写目标位置
// rel_cmd[i] = KNOB_REL_SKIP 表示“本次不控制该舵机”（不会被包含进 sync_write）
bool  knob_locked_write_rel(knob_servo_t *ks,
                            const uint16_t rel_cmd[KNOB_SERVO_N],
                            uint16_t time_ms, uint16_t speed);

/** 多圈：|abs-goal|；单圈：rel 环上差值 */
int knob_is_near_rel_goal(const knob_servo_t *ks, int idx,
                          uint16_t rel_goal, uint16_t abs_raw, uint16_t tol_raw);

// 工具：raw(相对零点) ↔ raw(舵机绝对)
uint16_t knob_rel_from_abs(const knob_servo_t *ks, int idx, uint16_t abs_raw);
uint16_t knob_abs_from_rel(const knob_servo_t *ks, int idx, uint16_t rel_raw);

// ===== 角度（定点，x100）工具函数 =====
// raw(0..4095) -> deg_x100
int32_t  knob_raw_to_deg_x100_signed(uint16_t raw);     // [-18000, +18000)
uint32_t knob_raw_to_deg_x100_0_360(uint16_t raw);      // [0, 36000)

int32_t  knob_rel_to_deg_x100_signed(uint16_t rel_raw); // 单圈 rel；多圈请用 manual_read_deg
uint32_t knob_rel_to_deg_x100_0_360(uint16_t rel_raw);

// deg_x100 -> rel_raw(0..4095)
uint16_t knob_deg_x100_to_rel_signed(int32_t deg_x100); // 输入建议 [-18000, +18000]
uint16_t knob_deg_x100_to_rel_0_360(uint32_t deg_x100); // 输入建议 [0, 36000)

// ===== 角度读写接口（推荐用 signed 版本） =====
bool knob_manual_read_rel_deg_signed_x100(knob_servo_t *ks, int32_t deg_out[KNOB_SERVO_N]);
bool knob_manual_read_rel_deg0_360_x100  (knob_servo_t *ks, uint32_t deg_out[KNOB_SERVO_N]);

bool knob_locked_write_deg_signed_x100(knob_servo_t *ks,
                                      const int32_t deg_cmd[KNOB_SERVO_N],
                                      uint16_t time_ms, uint16_t speed);

bool knob_locked_write_deg0_360_x100(knob_servo_t *ks,
                                    const uint32_t deg_cmd[KNOB_SERVO_N],
                                    uint16_t time_ms, uint16_t speed);

// ===== 锁定模式“就地接管”（上电/切锁定时避免乱转）=====
bool knob_locked_hold_current(knob_servo_t *ks, uint16_t time_ms, uint16_t speed);

/** 单通道写相对角（单 ID 开扭矩 + 写目标 + 读回包） */
typedef struct {
    uint8_t  sts_id;
    uint16_t rel_raw;
    uint16_t goal_abs;
    uint16_t goal_ext_raw;
    uint16_t abs_before;
    uint16_t abs_after;
    uint16_t abs_after_200ms;
    uint8_t  read_err;
    uint8_t  goal_wr_err;
    uint8_t  torque_err;
    uint8_t  read_after_err;
    uint8_t  read_after_200ms_err;
} knob_one_write_result_t;

bool knob_write_one_rel_signed_x100(knob_servo_t *ks,
                                    uint8_t ch,
                                    int32_t deg_x100,
                                    uint16_t time_ms,
                                    uint16_t speed,
                                    knob_one_write_result_t *result_out);

#ifdef __cplusplus
}
#endif
