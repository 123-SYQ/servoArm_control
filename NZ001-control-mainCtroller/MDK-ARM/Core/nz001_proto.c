#include "nz001_proto.h"

#include <string.h>

static const uint8_t k_joint_motor_id[NZ001_JOINT_COUNT] = {4u, 5u, 6u, 1u, 2u, 3u};

uint8_t Nz001_JointToMotorId(uint8_t joint)
{
    if (joint >= NZ001_JOINT_COUNT) {
        return 0u;
    }
    return k_joint_motor_id[joint];
}

uint8_t Nz001_MotorIdToJoint(uint8_t motor_id, uint8_t *joint_out)
{
    if (joint_out == NULL) {
        return 0u;
    }
    for (uint8_t i = 0u; i < NZ001_JOINT_COUNT; i++) {
        if (k_joint_motor_id[i] == motor_id) {
            *joint_out = i;
            return 1u;
        }
    }
    return 0u;
}

uint8_t Nz001_ResolveMotorId(uint8_t joint, uint8_t motor_id, uint8_t *out_id)
{
    if (out_id == NULL) {
        return 0u;
    }
    if (motor_id != 0u) {
        *out_id = motor_id;
        return 1u;
    }
    if (joint >= NZ001_JOINT_COUNT) {
        return 0u;
    }
    *out_id = k_joint_motor_id[joint];
    return 1u;
}

uint16_t Nz001_Crc16Ccitt(const uint8_t *data, uint16_t len)
{
    uint16_t crc = 0xFFFFu;

    if (data == NULL) {
        return crc;
    }

    for (uint16_t i = 0u; i < len; i++) {
        crc ^= (uint16_t)((uint16_t)data[i] << 8);
        for (uint8_t bit = 0u; bit < 8u; bit++) {
            if ((crc & 0x8000u) != 0u) {
                crc = (uint16_t)((crc << 1) ^ 0x1021u);
            } else {
                crc = (uint16_t)(crc << 1);
            }
        }
    }
    return crc;
}

uint16_t Nz001_FrameBuild(uint8_t *out,
                          uint16_t out_max,
                          uint8_t src,
                          uint8_t dst,
                          uint8_t type,
                          uint8_t flags,
                          uint8_t seq,
                          uint8_t session,
                          const uint8_t *payload,
                          uint16_t payload_len)
{
    uint16_t frame_len;
    uint16_t crc;

    if (out == NULL || payload_len > NZ001_PAYLOAD_MAX) {
        return 0u;
    }

    frame_len = (uint16_t)(NZ001_HDR_SIZE + payload_len + NZ001_CRC_SIZE);
    if (frame_len > out_max) {
        return 0u;
    }

    out[0] = NZ001_SOF0;
    out[1] = NZ001_SOF1;
    out[2] = NZ001_PROTO_VER;
    out[3] = src;
    out[4] = dst;
    out[5] = type;
    out[6] = flags;
    out[7] = seq;
    out[8] = session;
    out[9] = (uint8_t)(payload_len & 0xFFu);
    out[10] = (uint8_t)((payload_len >> 8) & 0xFFu);

    if (payload_len > 0u && payload != NULL) {
        memcpy(&out[NZ001_HDR_SIZE], payload, payload_len);
    }

    crc = Nz001_Crc16Ccitt(&out[2], (uint16_t)(9u + payload_len));
    out[NZ001_HDR_SIZE + payload_len] = (uint8_t)(crc & 0xFFu);
    out[NZ001_HDR_SIZE + payload_len + 1u] = (uint8_t)((crc >> 8) & 0xFFu);

    return frame_len;
}

uint8_t Nz001_FrameValidate(const uint8_t *frame, uint16_t frame_len, Nz001Frame *out)
{
    uint16_t payload_len;
    uint16_t expect_len;
    uint16_t crc_rx;
    uint16_t crc_calc;

    if (frame == NULL || out == NULL || frame_len < (NZ001_HDR_SIZE + NZ001_CRC_SIZE)) {
        return 0u;
    }
    if (frame[0] != NZ001_SOF0 || frame[1] != NZ001_SOF1) {
        return 0u;
    }

    payload_len = (uint16_t)frame[9] | ((uint16_t)frame[10] << 8);
    if (payload_len > NZ001_PAYLOAD_MAX) {
        return 0u;
    }

    expect_len = (uint16_t)(NZ001_HDR_SIZE + payload_len + NZ001_CRC_SIZE);
    if (frame_len != expect_len) {
        return 0u;
    }

    crc_rx = (uint16_t)frame[NZ001_HDR_SIZE + payload_len] |
             ((uint16_t)frame[NZ001_HDR_SIZE + payload_len + 1u] << 8);
    crc_calc = Nz001_Crc16Ccitt(&frame[2], (uint16_t)(9u + payload_len));
    if (crc_rx != crc_calc) {
        return 0u;
    }

    out->ver = frame[2];
    out->src = frame[3];
    out->dst = frame[4];
    out->type = frame[5];
    out->flags = frame[6];
    out->seq = frame[7];
    out->session = frame[8];
    out->len = payload_len;
    if (payload_len > 0u) {
        memcpy(out->payload, &frame[NZ001_HDR_SIZE], payload_len);
    }
    return 1u;
}

uint8_t Nz001_DstAccepts(uint8_t dst, uint8_t local_node)
{
    return (dst == local_node || dst == NZ001_NODE_BCAST) ? 1u : 0u;
}
