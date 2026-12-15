#include "sync_probe.h"
#include <string.h>

bool sync_probe_echo(const uint8_t *frame, size_t size, const uint8_t local[6],
                     uint8_t reply[34])
{
    static const uint8_t header[] = {0x88, 0xb5, 'P', 'T', 'V', 1};
    if (size < 34 || memcmp(frame, local, 6) ||
        memcmp(frame + 12, header, sizeof header))
        return false;
    uint8_t result[34];
    memcpy(result, frame + 6, 6);
    memcpy(result + 6, local, 6);
    memcpy(result + 12, frame + 12, 22);
    result[17] = 2;
    memcpy(reply, result, sizeof result);
    return true;
}
