#include "../firmware/sync_probe.h"
#include <assert.h>
#include <string.h>

int main(void)
{
    uint8_t frame[34] = {2,0,0,0,0,1, 2,0,0,0,0,2, 0x88,0xb5,'P','T','V',1};
    uint8_t board[6], master[6], id[16];
    memcpy(board, frame, 6);
    memcpy(master, frame + 6, 6);
    for (unsigned i = 0; i < sizeof id; i++)
        frame[18+i] = id[i] = (uint8_t)i;
    assert(!sync_probe_echo(frame, 33, board, frame));
    assert(!sync_probe_echo(frame, 34, master, frame));
    assert(sync_probe_echo(frame, 34, board, frame));
    assert(!memcmp(frame, master, 6) && !memcmp(frame+6, board, 6));
    assert(frame[17] == 2 && !memcmp(frame+18, id, 16));
    assert(!sync_probe_echo(frame, 34, master, frame));
    return 0;
}
