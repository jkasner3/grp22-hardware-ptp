#ifndef PTP_MAC_DRV_H
#define PTP_MAC_DRV_H
/* Driver for the frame mailbox (rtl/ptp_mac_mailbox.sv): send and receive PTP
 * frames and collect their CMAC hardware timestamps. Polled, single owner, no
 * interrupts, like ptp_servo_drv. It uses the same struct ptp_servo_io as the
 * servo driver: one io for the whole core (ptp_nic_core), servo at 0x000, mailbox
 * at 0x100. Offsets below are core byte addresses.
 *
 * Typical event loop:
 *   ptp_mac_receive()      -> ptp_decode() -> ptp_receive(rx.ts, rx.generation)
 *   ptp_mac_send(.., true, tag) for Delay_Req, then
 *   ptp_mac_tx_timestamp() -> ptp_transmitted(tag, ts, generation)
 * A generation of PTP_MAC_BAD_GEN never matches the clock: the timestamp was taken
 * while the clock was being stepped, and ptp_exchange drops it.
 */
#include "ptp_exchange.h"
#include "ptp_servo_drv.h"
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#define PTP_MAC_MAX_FRAME 128u            /* bytes stored per RX frame / sent per TX frame */
#define PTP_MAC_BAD_GEN   0xFFFFFFFFu

/* MB_FILTER bits: which EtherTypes the mailbox keeps (one 802.1Q tag skipped). */
enum {
    PTP_MAC_FILTER_PTP   = 1u << 0,       /* 0x88F7 PTP over Ethernet */
    PTP_MAC_FILTER_PROBE = 1u << 1,       /* 0x88B5 verify/ probes */
    PTP_MAC_FILTER_IPV4  = 1u << 2,       /* 0x0800 (PTP over UDP: parse in software) */
    PTP_MAC_FILTER_IPV6  = 1u << 3,       /* 0x86DD */
    PTP_MAC_FILTER_ALL   = 1u << 4
};
/* MB_FLAGS bits (sticky). */
enum {
    PTP_MAC_FLAG_RX_DROP   = 1u << 0,     /* RX FIFO full: a matching frame was lost */
    PTP_MAC_FLAG_TX_REJECT = 1u << 1,     /* send while busy, or bad length */
    PTP_MAC_FLAG_TXTS_DROP = 1u << 2,     /* TX timestamp FIFO full: a timestamp was lost */
    PTP_MAC_FLAG_RX_FCS    = 1u << 3      /* matching frame dropped for a bad FCS */
};

enum ptp_mac_rc {
    PTP_MAC_OK = 0,
    PTP_MAC_BAD_VERSION,                  /* init: no mailbox ("PMB1") at 0x100 */
    PTP_MAC_BUSY,                         /* send: previous frame still going out */
    PTP_MAC_BAD_LENGTH,                   /* send: length 0 or > PTP_MAC_MAX_FRAME */
    PTP_MAC_EMPTY                         /* receive / tx_timestamp: nothing queued */
};

struct ptp_mac_rx {
    uint8_t data[PTP_MAC_MAX_FRAME];      /* first min(length, 128) bytes, from the DA */
    uint16_t length;                      /* full frame length, FCS stripped */
    bool truncated;                       /* length > 128: only the first 128 bytes kept */
    struct ptp_time ts;                   /* CMAC RX timestamp (start of frame) */
    uint32_t generation;
};

struct ptp_mac_txts {
    uint16_t tag;
    struct ptp_time ts;                   /* CMAC TX timestamp */
    uint32_t generation;
};

/* Check MB_ID, set the filter, drop anything queued, clear sticky flags. */
enum ptp_mac_rc ptp_mac_init(const struct ptp_servo_io *io, uint32_t filter);
bool ptp_mac_link_up(const struct ptp_servo_io *io);
/* Queue one frame (from the destination MAC, no FCS; padded to 60 bytes by the
 * hardware). With timestamp, the CMAC returns a TX timestamp tagged with tag. */
enum ptp_mac_rc ptp_mac_send(const struct ptp_servo_io *io, const uint8_t *frame,
                             size_t length, bool timestamp, uint16_t tag);
/* Pop the oldest received frame into *out. */
enum ptp_mac_rc ptp_mac_receive(const struct ptp_servo_io *io, struct ptp_mac_rx *out);
/* Pop the oldest TX timestamp into *out. */
enum ptp_mac_rc ptp_mac_tx_timestamp(const struct ptp_servo_io *io, struct ptp_mac_txts *out);
/* Read MB_FLAGS; with clear, also clear the bits that were set. */
uint32_t ptp_mac_flags(const struct ptp_servo_io *io, bool clear);
const char *ptp_mac_strerror(enum ptp_mac_rc rc);
#endif
