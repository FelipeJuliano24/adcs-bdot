#ifndef CSP_KISS_H
#define CSP_KISS_H

#include <stdbool.h>
#include <stdint.h>

#include "csp_packet.h"

/* KISS framing, as used by the libcsp KISS interface. */
#define CSP_KISS_FEND      0xC0U
#define CSP_KISS_FESC      0xDBU
#define CSP_KISS_TFEND     0xDCU
#define CSP_KISS_TFESC     0xDDU
#define CSP_KISS_CMD_DATA  0x00U

/* FEND + command + worst-case escaped CSP frame + FEND. */
#define CSP_KISS_ENCODED_MAX_SIZE (3U + 2U * CSP_FRAME_MAX_SIZE)

typedef enum {
    CSP_KISS_RX_NONE = 0,   /* Byte consumed, no complete frame yet. */
    CSP_KISS_RX_FRAME,      /* decoder->frame holds decoder->length bytes. */
    CSP_KISS_RX_ERROR       /* Corrupted/oversized frame; length = bytes seen. */
} csp_kiss_rx_result_t;

typedef struct {
    uint8_t frame[CSP_FRAME_MAX_SIZE];
    uint16_t length;
    bool in_frame;      /* An opening FEND was seen. */
    bool has_command;   /* The KISS command byte of this frame was consumed. */
    bool escaped;
    bool ignoring;      /* Non-data KISS command: discard silently. */
    bool corrupted;     /* Overflow or invalid escape: report on closing FEND. */
    bool restart;       /* Previous push returned a frame; clear on next byte. */
} csp_kiss_decoder_t;

#ifdef __cplusplus
extern "C" {
#endif

void csp_kiss_decoder_reset(csp_kiss_decoder_t *decoder);

/*
 * Feeds one received byte.  When CSP_KISS_RX_FRAME or CSP_KISS_RX_ERROR is
 * returned, decoder->frame/length stay valid until the next call.
 */
csp_kiss_rx_result_t csp_kiss_decoder_push(csp_kiss_decoder_t *decoder, uint8_t byte);

/*
 * Wraps a raw CSP frame as FEND | 0x00 | escaped frame | FEND.
 * Returns the encoded size, or 0 if capacity is insufficient.
 */
uint16_t csp_kiss_encode(const uint8_t *frame, uint16_t length,
                         uint8_t *out, uint16_t capacity);

#ifdef __cplusplus
}
#endif

#endif /* CSP_KISS_H */
