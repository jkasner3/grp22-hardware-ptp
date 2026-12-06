#ifndef SYNC_PROBE_H
#define SYNC_PROBE_H
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

/* Untagged lab Ethernet, experimental EtherType 0x88b5. The driver logs
 * payload bytes 4..19 as a hex probe ID alongside CMAC RX and tagged TX
 * timestamps. Never pass verification frames to the clock servo.
 * Input and output may be the same buffer. Output excludes FCS and padding.
 */
bool sync_probe_echo(const uint8_t *frame, size_t size, const uint8_t local[6],
                     uint8_t reply[34]);
#endif
