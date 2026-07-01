#ifndef PROTO_MOTOR_SLAVE_H
#define PROTO_MOTOR_SLAVE_H

#include <stdint.h>
#include "nz001_proto.h"

#ifdef __cplusplus
extern "C" {
#endif

void ProtoMotor_SlaveInit(void);
void ProtoMotor_SlaveOnHello(uint8_t src_node);
uint8_t ProtoMotor_SlaveHandleFrame(const Nz001Frame *frame);
void ProtoMotor_SlaveService(uint32_t now_ms);
void ProtoMotor_SlaveClearFault(void);

uint8_t ProtoMotor_SlaveGetSessionId(void);
uint8_t ProtoMotor_SlaveGetSessionOwner(void);

#ifdef __cplusplus
}
#endif

#endif /* PROTO_MOTOR_SLAVE_H */
