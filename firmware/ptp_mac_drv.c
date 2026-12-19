/* Frame mailbox driver: see ptp_mac_drv.h and rtl/ptp_mac_mailbox.sv. */
#include "ptp_mac_drv.h"

enum {
    MB_ID = 0x100, MB_STATUS = 0x104, MB_FILTER = 0x108, MB_FLAGS = 0x10C,
    RX_LEN = 0x120, RX_TS_NS = 0x124, RX_TS_SEC_LO = 0x128, RX_TS_SEC_HI = 0x12C,
    RX_GEN = 0x130, RX_POP = 0x134,
    TX_CTRL = 0x140, TX_TAG = 0x144,
    TXTS_TAG = 0x150, TXTS_NS = 0x154, TXTS_SEC_LO = 0x158, TXTS_SEC_HI = 0x15C,
    TXTS_GEN = 0x160, TXTS_POP = 0x164,
    RX_DATA = 0x200, TX_DATA = 0x300
};
enum { ST_RX_AVAIL = 1u << 0, ST_TX_BUSY = 1u << 1, ST_TXTS_AVAIL = 1u << 2, ST_LINK = 1u << 3 };
#define MB_ID_VALUE 0x504D4231u           /* "PMB1" */

static uint32_t rd(const struct ptp_servo_io *io, uint32_t off) { return io->read(io->ctx, off); }
static void wr(const struct ptp_servo_io *io, uint32_t off, uint32_t v) { io->write(io->ctx, off, v); }

enum ptp_mac_rc ptp_mac_init(const struct ptp_servo_io *io, uint32_t filter)
{
    if (rd(io, MB_ID) != MB_ID_VALUE) return PTP_MAC_BAD_VERSION;
    wr(io, MB_FILTER, filter & 0x1Fu);
    /* Drain: each pop removes one entry; the FIFOs hold at most 16 (4-bit counts). */
    for (int i = 0; i < 16 && (rd(io, MB_STATUS) & ST_RX_AVAIL); i++) wr(io, RX_POP, 1);
    for (int i = 0; i < 16 && (rd(io, MB_STATUS) & ST_TXTS_AVAIL); i++) wr(io, TXTS_POP, 1);
    wr(io, MB_FLAGS, 0xFu);
    return PTP_MAC_OK;
}

bool ptp_mac_link_up(const struct ptp_servo_io *io)
{
    return (rd(io, MB_STATUS) & ST_LINK) != 0;
}

enum ptp_mac_rc ptp_mac_send(const struct ptp_servo_io *io, const uint8_t *frame,
                             size_t length, bool timestamp, uint16_t tag)
{
    if (length == 0 || length > PTP_MAC_MAX_FRAME) return PTP_MAC_BAD_LENGTH;
    if (rd(io, MB_STATUS) & ST_TX_BUSY) return PTP_MAC_BUSY;
    for (size_t w = 0; w < (length + 3) / 4; w++) {
        uint32_t v = 0;
        for (size_t j = 0; j < 4; j++)
            if (4 * w + j < length) v |= (uint32_t)frame[4 * w + j] << (8 * j);
        wr(io, TX_DATA + 4 * (uint32_t)w, v);   /* bytes past length are masked by the hardware */
    }
    wr(io, TX_TAG, tag);
    wr(io, TX_CTRL, (uint32_t)length | (timestamp ? 1u << 16 : 0u));
    return PTP_MAC_OK;
}

static struct ptp_time read_time(const struct ptp_servo_io *io, uint32_t ns_off)
{
    struct ptp_time t;
    t.nanoseconds = rd(io, ns_off);
    t.seconds = (uint64_t)rd(io, ns_off + 4) | ((uint64_t)(rd(io, ns_off + 8) & 0xFFFFu) << 32);
    return t;
}

enum ptp_mac_rc ptp_mac_receive(const struct ptp_servo_io *io, struct ptp_mac_rx *out)
{
    if (!(rd(io, MB_STATUS) & ST_RX_AVAIL)) return PTP_MAC_EMPTY;
    uint32_t len = rd(io, RX_LEN);
    out->length = (uint16_t)(len & 0x3FFFu);
    out->truncated = (len >> 16) & 1u;
    size_t n = out->length < PTP_MAC_MAX_FRAME ? out->length : PTP_MAC_MAX_FRAME;
    for (size_t w = 0; w < (n + 3) / 4; w++) {
        uint32_t v = rd(io, RX_DATA + 4 * (uint32_t)w);
        for (size_t j = 0; j < 4 && 4 * w + j < n; j++) out->data[4 * w + j] = (uint8_t)(v >> (8 * j));
    }
    out->ts = read_time(io, RX_TS_NS);
    out->generation = rd(io, RX_GEN);
    wr(io, RX_POP, 1);
    return PTP_MAC_OK;
}

enum ptp_mac_rc ptp_mac_tx_timestamp(const struct ptp_servo_io *io, struct ptp_mac_txts *out)
{
    if (!(rd(io, MB_STATUS) & ST_TXTS_AVAIL)) return PTP_MAC_EMPTY;
    out->tag = (uint16_t)rd(io, TXTS_TAG);
    out->ts = read_time(io, TXTS_NS);
    out->generation = rd(io, TXTS_GEN);
    wr(io, TXTS_POP, 1);
    return PTP_MAC_OK;
}

uint32_t ptp_mac_flags(const struct ptp_servo_io *io, bool clear)
{
    uint32_t f = rd(io, MB_FLAGS) & 0xFu;
    if (clear && f) wr(io, MB_FLAGS, f);
    return f;
}

const char *ptp_mac_strerror(enum ptp_mac_rc rc)
{
    switch (rc) {
    case PTP_MAC_OK: return "ok";
    case PTP_MAC_BAD_VERSION: return "no frame mailbox (MB_ID != PMB1)";
    case PTP_MAC_BUSY: return "TX busy";
    case PTP_MAC_BAD_LENGTH: return "frame length must be 1..128";
    case PTP_MAC_EMPTY: return "nothing queued";
    }
    return "unknown";
}
