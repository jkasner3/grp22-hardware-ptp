# Project brief

## The idea
IE 421 (Prof. David Lariviere) final project, Group 22: a **hardware PTP (IEEE 1588) module on an FPGA**.
Ethernet PTP packets are timestamped in hardware, and those timestamps are used to sync the FPGA's
clock to a master clock. Target: within ~1 µs of the master, ideally tens of ns.
Motivation: HFT firms need tightly synced clocks to measure latency, order events across machines
and meet regulatory requirements. Software timestamping is limited to tens of µs; hardware
timestamping at the MAC gets to tens of ns.

## Team and owners
- **Arnav Gupta** (group leader): CMAC integration and link bring-up, Linux master (linuxptp) setup,
  software-only PTP baseline for comparison, overall integration
- **Joe Kasner**: RTL clock servo and its testbench (see `docs/servo.md`)
- **Ayush Jain**: PTP message handling in firmware (Sync/Follow_Up/Delay_Req/Delay_Resp), plus a
  software model of the servo to tune gains
- **Sathya Mitiran**: adjustable clock (step + frequency adjust), helping with CMAC integration

Ayush and Sathya are not graduating this semester; the professor suggested continuing as an
IE 497 project (possibly featured in a new FPGA board release).

## Architecture (as of 11/17)
- Board: **Alveo U55C**, using the Xilinx **100G CMAC**'s built-in PTP timestamping
- Adjustable time-of-day clock that feeds the CMAC and can be stepped or sped up / slowed down
- QSFP28 link to the master; PTP packets filtered out and their hardware timestamps captured
- Clock-correction servo (offset/delay from t1..t4, PI controller)
- Firmware runs the PTP message exchange and passes timestamps to the servo
- Master: Linux PC running linuxptp

## Schedule (from proposal)
- Week 1 (11/2): overview, PTP research, pitch to professor
- Week 2 (11/9): finalize architecture and responsibilities
- Week 3 (11/16): individual contributions + unit testing
- Week 4 (11/23): integration
- Week 5 (11/30): lab bring-up/testing
- Week 6 (12/7): presentation and final report

## Open questions
- Is there a lab PC with a 100G NIC with HW timestamping to act as master?
- How to measure FPGA-vs-master accuracy without SMA/PPS on the Alveo?
- Exact CMAC PTP timestamp format / clocking (PG203)
