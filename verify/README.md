# Measuring U55C synchronization

Run on a direct, untagged Ethernet link after linuxptp and the FPGA servo have settled. Probes use experimental EtherType 0x88b5 and a random 128-bit ID. They must bypass the servo. Timestamp all four events at their respective MACs. Keep both time-of-day counters continuous during a capture and use the same master PHC that drives PTP.

## Board hook

Route received probe frames and CMAC RX timestamps to the driver. Call `sync_probe_echo` from `firmware/sync_probe.c` with the complete Ethernet header. On success, queue the returned 34-byte reply through the normal TX path with MAC padding/FCS and request a two-step hardware TX timestamp. Bind its TX tag to the 16-byte probe ID at Ethernet offset 18. Retire that tag when its timestamp arrives. If the event is lost, drain outstanding events before recycling the tag. Keep RX time and clock generation from arrival and TX time and generation from transmission. A generation increments on every board clock step.

Export the board CSV with this exact header. Write the ID as 32 lowercase hex digits and timestamps as integer nanoseconds (seconds times 1000000000 plus nanoseconds). Leave a missing timestamp blank. A lost probe can also be omitted. Start a fresh export for each run.

    probe,board_rx_ns,board_tx_ns,rx_generation,tx_generation

## Master capture

Use a 64-bit x86 Linux master with Python 3 and raw-socket privileges. Check `ethtool -T IFACE` for hardware TX, hardware RX, a PHC, and support for the all-packet RX filter. Ensure the active NIC timestamp configuration enables TX hardware timestamping and RX timestamps for the experimental EtherType while linuxptp runs. A PTP-event-only RX filter will lose the echo timestamp. The capture tool leaves interface-wide configuration to the operator. Missing raw hardware timestamps are recorded as missing.

Example one-minute run from the repository root (replace interface and board address):

    sudo python3 verify/master.py enp1s0 02:00:00:00:00:01 master.csv --count 60
    python3 verify/score.py master.csv board.csv --count 60 --tolerance-ns 100

The count and tolerance above are examples. Select tolerance, run duration and permitted loss before testing. By default every attempt must have four timestamps. The verdict covers the sampled instants. Repeat idle and under load, and repeat with a known board-clock step applied before starting the capture with the servo paused to check detection. Restore the servo before repeating the lock test.

## Interpretation

Let L = board TX minus master RX and U = board RX minus master TX. Nonnegative propagation delays bound board-minus-master offset to [L,U], assuming negligible relative frequency drift over each echo, continuous clocks, and hardware capture at the specified reference planes. Large turnaround or uncalibrated timestamp errors weaken the claim. Keep turnaround short and account for any known timestamp uncertainty in the error budget.

Default bound mode passes when every interval fits inside the tolerance, fails when any interval lies entirely outside it and otherwise returns inconclusive. Wide intervals can preclude a tight accuracy claim on a healthy link. Use `--mode symmetric` to score the midpoint under an explicit equal-delay assumption. Both modes report signed mean offset, p95 and peak absolute midpoint offset, worst bound and maximum estimated mean path delay. Exit codes are 0 pass, 1 fail and 2 inconclusive or unusable.

Host regression checks:

    python3 -m unittest discover -s verify -p test_score.py
    cc -std=c11 -Wall -Wextra -Werror firmware/sync_probe.c tests/probe_test.c -o probe_test
    ./probe_test
