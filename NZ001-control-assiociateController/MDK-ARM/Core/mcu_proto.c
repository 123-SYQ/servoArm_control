#include "mcu_proto.h"

#include "mcu_link.h"
#include <string.h>

typedef enum {
    PARSE_WAIT_SOF0 = 0,
    PARSE_WAIT_SOF1,
    PARSE_COLLECT
} ParseState;

static uint8_t s_local_node;
static uint32_t s_caps;
static uint8_t s_tx_seq;
static ParseState s_parse_state;
static uint16_t s_collect_idx;
static uint8_t s_rx_frame[NZ001_FRAME_MAX];
static McuProto_RxHandlerFn s_rx_handler;
static void *s_rx_user;
static McuProtoPendingAck s_pending_ack;
static uint8_t s_last_ack_type;
static uint8_t s_last_ack_seq;
static uint8_t s_last_ack_valid;
static uint8_t s_estop_latched;
static uint32_t s_rx_ok;
static uint32_t s_rx_crc_err;
static uint32_t s_tx_frames;

static void reset_parser(void)
{
    s_parse_state = PARSE_WAIT_SOF0;
    s_collect_idx = 0u;
}

static uint16_t expected_payload_len(void)
{
    if (s_collect_idx < NZ001_HDR_SIZE) {
        return 0u;
    }
    return (uint16_t)s_rx_frame[9] | ((uint16_t)s_rx_frame[10] << 8);
}

static uint16_t expected_frame_len(void)
{
    uint16_t plen = expected_payload_len();
    if (plen > NZ001_PAYLOAD_MAX) {
        return 0u;
    }
    return (uint16_t)(NZ001_HDR_SIZE + plen + NZ001_CRC_SIZE);
}

static void handle_ack_rx(const Nz001Frame *frame)
{
    if (frame->len < sizeof(Nz001AckPayload)) {
        return;
    }

    const Nz001AckPayload *ack = (const Nz001AckPayload *)frame->payload;
    s_last_ack_type = ack->orig_type;
    s_last_ack_seq = ack->orig_seq;
    s_last_ack_valid = 1u;

    if (s_pending_ack.active != 0u &&
        s_pending_ack.type == ack->orig_type &&
        s_pending_ack.seq == ack->orig_seq) {
        s_pending_ack.active = 0u;
    }
}

static void handle_error_rx(const Nz001Frame *frame)
{
    if (frame->len < sizeof(Nz001ErrorPayload)) {
        return;
    }

    const Nz001ErrorPayload *err = (const Nz001ErrorPayload *)frame->payload;
    if (s_pending_ack.active != 0u &&
        s_pending_ack.type == err->orig_type &&
        s_pending_ack.seq == err->orig_seq) {
        s_pending_ack.active = 0u;
    }
}

static void auto_reply_ack(const Nz001Frame *frame)
{
    if ((frame->flags & NZ001_FLG_ACK_REQ) == 0u) {
        return;
    }
    if ((frame->flags & NZ001_FLG_ACK) != 0u) {
        return;
    }
    if (frame->type == NZ001_MSG_ACK || frame->type == NZ001_MSG_ERROR) {
        return;
    }
    (void)McuProto_SendAck(frame->src, frame->type, frame->seq);
}

static void dispatch_frame(const Nz001Frame *frame)
{
    if (frame->type == NZ001_MSG_ACK) {
        handle_ack_rx(frame);
    } else if (frame->type == NZ001_MSG_ERROR) {
        handle_error_rx(frame);
    }

    if (frame->type == NZ001_MSG_ESTOP &&
        (frame->flags & NZ001_FLG_URGENT) != 0u) {
        s_estop_latched = 1u;
    }

    auto_reply_ack(frame);

    if (s_rx_handler != NULL) {
        s_rx_handler(frame, s_rx_user);
    }
}

static void try_finish_frame(void)
{
    Nz001Frame frame;
    uint16_t frame_len = expected_frame_len();

    if (frame_len == 0u || s_collect_idx < frame_len) {
        return;
    }

    if (Nz001_FrameValidate(s_rx_frame, frame_len, &frame) == 0u) {
        s_rx_crc_err++;
        reset_parser();
        return;
    }

    if (Nz001_DstAccepts(frame.dst, s_local_node) == 0u) {
        reset_parser();
        return;
    }

    s_rx_ok++;
    dispatch_frame(&frame);
    reset_parser();
}

static void parser_feed(uint8_t byte)
{
    switch (s_parse_state) {
    case PARSE_WAIT_SOF0:
        if (byte == NZ001_SOF0) {
            s_rx_frame[0] = byte;
            s_collect_idx = 1u;
            s_parse_state = PARSE_WAIT_SOF1;
        }
        break;

    case PARSE_WAIT_SOF1:
        if (byte == NZ001_SOF1) {
            s_rx_frame[1] = byte;
            s_collect_idx = 2u;
            s_parse_state = PARSE_COLLECT;
        } else if (byte == NZ001_SOF0) {
            s_rx_frame[0] = byte;
            s_collect_idx = 1u;
            s_parse_state = PARSE_WAIT_SOF1;
        } else {
            reset_parser();
        }
        break;

    case PARSE_COLLECT:
        if (s_collect_idx >= NZ001_FRAME_MAX) {
            reset_parser();
            return;
        }

        s_rx_frame[s_collect_idx++] = byte;

        if (s_collect_idx == NZ001_HDR_SIZE) {
            if (expected_payload_len() > NZ001_PAYLOAD_MAX) {
                reset_parser();
                return;
            }
        }

        try_finish_frame();
        break;

    default:
        reset_parser();
        break;
    }
}

static uint8_t send_frame(uint8_t dst,
                          uint8_t type,
                          uint8_t flags,
                          uint8_t session,
                          const void *payload,
                          uint16_t payload_len,
                          uint8_t auto_seq,
                          uint8_t explicit_seq)
{
    uint8_t tx_buf[NZ001_FRAME_MAX];
    uint16_t frame_len;
    uint8_t seq = auto_seq ? s_tx_seq++ : explicit_seq;

    frame_len = Nz001_FrameBuild(tx_buf,
                                 (uint16_t)sizeof(tx_buf),
                                 s_local_node,
                                 dst,
                                 type,
                                 flags,
                                 seq,
                                 session,
                                 (const uint8_t *)payload,
                                 payload_len);
    if (frame_len == 0u) {
        return 0u;
    }

    if (McuLink_Write(tx_buf, frame_len, MCU_PROTO_TX_TIMEOUT_MS) != HAL_OK) {
        return 0u;
    }

    s_tx_frames++;
    if (auto_seq != 0u && (flags & NZ001_FLG_ACK_REQ) != 0u) {
        s_pending_ack.active = 1u;
        s_pending_ack.seq = seq;
        s_pending_ack.type = type;
        s_pending_ack.sent_ms = HAL_GetTick();
    }
    return 1u;
}

void McuProto_Init(uint8_t local_node, UART_HandleTypeDef *huart, uint32_t caps)
{
    s_local_node = local_node;
    s_caps = caps;
    s_tx_seq = 1u;
    s_rx_handler = NULL;
    s_rx_user = NULL;
    s_pending_ack.active = 0u;
    s_last_ack_valid = 0u;
    s_estop_latched = 0u;
    s_rx_ok = 0u;
    s_rx_crc_err = 0u;
    s_tx_frames = 0u;
    reset_parser();
    McuLink_Init(huart);
}

void McuProto_Service(void)
{
    uint8_t byte;

    while (McuLink_ReadByte(&byte) != 0) {
        parser_feed(byte);
    }
}

void McuProto_SetRxHandler(McuProto_RxHandlerFn fn, void *user)
{
    s_rx_handler = fn;
    s_rx_user = user;
}

uint8_t McuProto_GetNodeId(void)
{
    return s_local_node;
}

uint8_t McuProto_NextSeq(void)
{
    return s_tx_seq;
}

uint8_t McuProto_Send(uint8_t dst,
                      uint8_t type,
                      uint8_t flags,
                      uint8_t session,
                      const void *payload,
                      uint16_t payload_len)
{
    return send_frame(dst, type, flags, session, payload, payload_len, 1u, 0u);
}

uint8_t McuProto_SendAck(uint8_t dst, uint8_t orig_type, uint8_t orig_seq)
{
    Nz001AckPayload ack;

    ack.orig_type = orig_type;
    ack.orig_seq = orig_seq;
    return send_frame(dst,
                      NZ001_MSG_ACK,
                      (uint8_t)(NZ001_FLG_ACK | NZ001_FLG_RESP),
                      0u,
                      &ack,
                      (uint16_t)sizeof(ack),
                      0u,
                      orig_seq);
}

uint8_t McuProto_SendError(uint8_t dst,
                           uint8_t orig_type,
                           uint8_t orig_seq,
                           uint16_t err_code,
                           uint16_t detail)
{
    Nz001ErrorPayload err;

    err.orig_type = orig_type;
    err.orig_seq = orig_seq;
    err.err_code = err_code;
    err.detail = detail;

    return send_frame(dst,
                      NZ001_MSG_ERROR,
                      (uint8_t)(NZ001_FLG_RESP | NZ001_FLG_ERR),
                      0u,
                      &err,
                      (uint16_t)sizeof(err),
                      0u,
                      orig_seq);
}

uint8_t McuProto_SendHello(uint8_t dst)
{
    Nz001HelloPayload hello;

    hello.node_id = s_local_node;
    hello.fw_major = MCU_PROTO_FW_MAJOR;
    hello.fw_minor = MCU_PROTO_FW_MINOR;
    hello.caps = s_caps;

    return McuProto_Send(dst,
                         NZ001_MSG_HELLO,
                         NZ001_FLG_ACK_REQ,
                         0u,
                         &hello,
                         (uint16_t)sizeof(hello));
}

const McuProtoPendingAck *McuProto_GetPendingAck(void)
{
    return &s_pending_ack;
}

uint8_t McuProto_IsAckReceived(uint8_t type, uint8_t seq)
{
    if (s_last_ack_valid == 0u) {
        return 0u;
    }
    if (s_last_ack_type != type || s_last_ack_seq != seq) {
        return 0u;
    }
    return 1u;
}

uint32_t McuProto_GetRxOkCount(void)
{
    return s_rx_ok;
}

uint32_t McuProto_GetRxCrcErrCount(void)
{
    return s_rx_crc_err;
}

uint32_t McuProto_GetTxFrameCount(void)
{
    return s_tx_frames;
}

uint8_t McuProto_IsEstopLatched(void)
{
    return s_estop_latched;
}

void McuProto_ClearEstop(void)
{
    s_estop_latched = 0u;
}
