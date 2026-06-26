#ifndef MCU_PROTO_H
#define MCU_PROTO_H

#include <stdint.h>
#include "stm32f1xx_hal.h"
#include "nz001_proto.h"

#ifdef __cplusplus
extern "C" {
#endif

#ifndef MCU_PROTO_TX_TIMEOUT_MS
#define MCU_PROTO_TX_TIMEOUT_MS  20u
#endif

#ifndef MCU_PROTO_FW_MAJOR
#define MCU_PROTO_FW_MAJOR  0u
#endif

#ifndef MCU_PROTO_FW_MINOR
#define MCU_PROTO_FW_MINOR  1u
#endif

typedef void (*McuProto_RxHandlerFn)(const Nz001Frame *frame, void *user);

typedef struct {
    uint8_t  active;
    uint8_t  seq;
    uint8_t  type;
    uint32_t sent_ms;
} McuProtoPendingAck;

void McuProto_Init(uint8_t local_node, UART_HandleTypeDef *huart, uint32_t caps);
void McuProto_Service(void);

void McuProto_SetRxHandler(McuProto_RxHandlerFn fn, void *user);

uint8_t McuProto_GetNodeId(void);
uint8_t McuProto_NextSeq(void);

uint8_t McuProto_Send(uint8_t dst,
                      uint8_t type,
                      uint8_t flags,
                      uint8_t session,
                      const void *payload,
                      uint16_t payload_len);

uint8_t McuProto_SendAck(uint8_t dst, uint8_t orig_type, uint8_t orig_seq);
uint8_t McuProto_SendError(uint8_t dst,
                           uint8_t orig_type,
                           uint8_t orig_seq,
                           uint16_t err_code,
                           uint16_t detail);

uint8_t McuProto_SendHello(uint8_t dst);

const McuProtoPendingAck *McuProto_GetPendingAck(void);
uint8_t McuProto_IsAckReceived(uint8_t type, uint8_t seq);

uint32_t McuProto_GetRxOkCount(void);
uint32_t McuProto_GetRxCrcErrCount(void);
uint32_t McuProto_GetTxFrameCount(void);
uint8_t McuProto_IsEstopLatched(void);
void McuProto_ClearEstop(void);

#ifdef __cplusplus
}
#endif

#endif /* MCU_PROTO_H */
