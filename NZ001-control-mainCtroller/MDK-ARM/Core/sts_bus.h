#include "stm32f1xx_hal.h"
#include <stdint.h>
#include <stdbool.h>

#ifdef __cplusplus
extern "C" {
#endif

// ===== 协议常量 =====
#define STS_HDR              0xFF
#define STS_BROADCAST_ID     0xFE

#define STS_INST_PING        0x01
#define STS_INST_READ        0x02
#define STS_INST_WRITE       0x03
#define STS_INST_SYNC_READ   0x82
#define STS_INST_SYNC_WRITE  0x83

// 常用地址（按你当前用到的）
#define STS_ADDR_TORQUE_SW   0x28
#define STS_ADDR_GOAL_POS    0x2A   // 连续写 6 字节：pos(2)+time(2)+speed(2)
#define STS_ADDR_PRESENT_POS 0x38   // 连续读 2 字节

// 生产/配置常用地址（按你给的磁编码 STS 内存表）
#define STS_ADDR_ID          0x05
#define STS_ADDR_MIN_ANGLE_LIM 0x09u // uint16 LE；多圈时 min=max=0
#define STS_ADDR_PHASE       0x12   // 特殊功能字节；BIT4=1 多圈大角度反馈
#define STS_ADDR_MAX_ANGLE_LIM 0x0Bu // uint16 LE；单圈默认 4095
#define STS_ANGLE_LIM_SINGLE_MAX 4095u
#define STS_ADDR_LOCK_FLAG   0x37   // 写0：允许 EPROM 掉电保存；写1：禁止掉电保存（仅影响写入是否保存）
#define STS_PHASE_BIT4_MULTI 0x10u

typedef struct {
    UART_HandleTypeDef *huart;
    uint32_t tx_timeout_ms;
    uint32_t rx_timeout_ms;
} sts_bus_t;

// 初始化
void  sts_bus_init(sts_bus_t *bus, UART_HandleTypeDef *huart, uint32_t tx_to_ms, uint32_t rx_to_ms);

// 如果 USART3 之前被 DMA+IDLE 占用，先调用这个“抢占总线”
// mx_uart_init: 传入 MX_USART3_UART_Init（函数指针），用于重启UART
void  sts_bus_force_polling(sts_bus_t *bus, void (*mx_uart_init)(void));

// 基本指令
bool  sts_ping(sts_bus_t *bus, uint8_t id);
bool  sts_read(sts_bus_t *bus, uint8_t id, uint8_t addr, uint8_t len, uint8_t *out);
bool  sts_write(sts_bus_t *bus, uint8_t id, uint8_t addr, const uint8_t *data, uint8_t len);
/** 单 ID 读写并带回包工作状态（err=0 为正常） */
bool  sts_read_ex(sts_bus_t *bus, uint8_t id, uint8_t addr, uint8_t len,
                   uint8_t *out, uint8_t *status_err_out);
bool  sts_write_ex(sts_bus_t *bus, uint8_t id, uint8_t addr, const uint8_t *data, uint8_t len,
                    uint8_t *status_err_out);

// 业务快捷
bool  sts_read_present_pos(sts_bus_t *bus, uint8_t id, uint16_t *out_pos);
bool  sts_read_present_pos_ex(sts_bus_t *bus, uint8_t id, uint16_t *out_pos, uint8_t *status_err_out);
bool  sts_set_torque(sts_bus_t *bus, uint8_t id, uint8_t on); // 0/1
bool  sts_set_torque_ex(sts_bus_t *bus, uint8_t id, uint8_t on, uint8_t *status_err_out);
bool  sts_write_goal_pos(sts_bus_t *bus, uint8_t id, uint16_t pos, uint16_t time_ms, uint16_t speed);
bool  sts_write_goal_pos_ex(sts_bus_t *bus, uint8_t id, uint16_t pos, uint16_t time_ms, uint16_t speed,
                            uint8_t *status_err_out);

// ===== 生产/配置：EPROM 保护锁与 ID 设置 =====
bool  sts_eprom_unlock(sts_bus_t *bus, uint8_t id_or_broadcast); // 写0
bool  sts_eprom_lock(sts_bus_t *bus, uint8_t id_or_broadcast);   // 写1

// 广播方式设置 ID：适用于“总线上只接 1 个舵机”的场景（广播写无回包）
bool  sts_set_id_by_broadcast(sts_bus_t *bus, uint8_t new_id, bool lock_back);

// 已知旧 ID 时设置新 ID（更稳妥：可读回验证）
bool  sts_set_id(sts_bus_t *bus, uint8_t old_id, uint8_t new_id, bool lock_back);

// 同步写（广播，不回包）
bool  sts_sync_write(sts_bus_t *bus, uint8_t addr, uint8_t per_len,
                     const uint8_t *ids, uint8_t n,
                     const uint8_t *payload /* n*per_len */);

// 同步写目标位置（6字节/舵机）
bool  sts_sync_write_goal_pos(sts_bus_t *bus,
                             const uint8_t *ids, uint8_t n,
                             const uint16_t *pos_raw, uint16_t time_ms, uint16_t speed);
/** 同步写目标位置（有符号扩展位置，2字节补码） */
bool  sts_sync_write_goal_pos_i16(sts_bus_t *bus,
                                  const uint8_t *ids, uint8_t n,
                                  const int16_t *pos_step, uint16_t time_ms, uint16_t speed);

#ifdef __cplusplus
}
#endif
