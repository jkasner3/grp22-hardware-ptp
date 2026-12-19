# CMAC top level: from QSFP28 to firmware

This connects the servo and clock to the real 100G CMAC and gives the firmware one register
interface for everything. It is the piece between "verified in simulation" and "runs on the U55C".

```
QSFP28 ── cmac_ptp (100G CMAC, CAUI-4, RS-FEC, 1588 two-step) ── ptp_nic_core ── axil_cc ── firmware
          hw/ip.tcl                                              rtl/            (AXI4-Lite CDC)
                                          ptp_cmac_subsystem (hw/)
```

| File | What it is |
|---|---|
| `rtl/ptp_mac_mailbox.sv` | PTP frames and their CMAC timestamps ↔ AXI4-Lite registers (RX FIFO, TX buffer, TX timestamp FIFO) |
| `rtl/ptp_axil_split.sv` | One AXI4-Lite port → servo (0x000–0x0FF) + mailbox (0x100–0x3FF) |
| `rtl/ptp_nic_core.sv` | Servo + clock + mailbox behind that one port: everything on the CMAC's user side |
| `hw/ip.tcl` | Creates the CMAC IP (U55C QSFP0) and the AXI4-Lite clock converter |
| `hw/ptp_cmac_subsystem.sv` | CMAC + core + clock converter + link bring-up: drop-in for a block design or a Vitis RTL kernel |
| `hw/vitis/` | The Vitis RTL kernel for the U55C XRT shell (`ptp_krnl.v`, packaging, QSFP connectivity, `build.sh`) |
| `host/` | `ptp_host`: the slave program on hft05 (XRT + `ptp_client`), and the `ptp4l` master config. See [hft05_bringup.md](hft05_bringup.md) |
| `hw/build_subsystem.tcl` | Out-of-context synth + P&R with the real CMAC (timing, resources, CDC) |
| `firmware/ptp_mac_drv.{h,c}` | C driver for the mailbox (same `struct ptp_servo_io` as the servo driver) |
| `tb/tb_ptp_nic_core.sv` | Core vs. a behavioral CMAC model, 11 tests, part of `sim/run_sim.ps1` (`nic`) |
| `tests/cosim/tb_mac_drv_cosim.sv`, `mac_drv_cosim.c` | The real C driver against the real core, with a loopback CMAC model (`run_cosim.ps1 -Which mac`) |
| `firmware/ptp_client.{h,c}` | The PTP slave event loop: mailbox → `ptp_exchange` → servo, Delay_Req, probe echo. One call, `ptp_client_poll()` |
| `tests/cosim/tb_client_cosim.sv`, `client_cosim.c` | `ptp_client` against the real core and a two-step E2E master in C (`run_cosim.ps1 -Which client`) |

## Why a register mailbox, and why one port

PTP is a few frames per second, so the firmware moves frames through registers instead of DMA:
a 60-byte Delay_Req is 15 register writes. That keeps the hardware small and the same on any host.

**Decided (2026-12-18): the firmware runs on the hft05 host CPU over PCIe**, not on a soft processor.
Hardware timestamps make software latency irrelevant to accuracy, and a Linux program is far easier
to debug and log. Everything the firmware needs, servo and frames, sits behind **one AXI4-Lite
slave**. Each register access becomes a PCIe read or write (~1 µs), so one exchange takes well under
a millisecond, against a sync interval of 1 s or 1/8 s. Two ways to expose that port to the host remain:

- **Vitis RTL kernel on the U55C XRT shell**: `ptp_cmac_subsystem` is the kernel body, `s_axil` is
  `s_axi_control`, and the host calls `xrt::ip::read_register/write_register`. The GT pins are
  connected the way AMD's U55C network examples connect their CMAC kernels.
- **Vivado design with a PCIe bridge** (XDMA / QDMA AXI-Lite master on a BAR): the host `mmap`s the
  BAR (`/sys/bus/pci/devices/<bdf>/resourceN`) and reads and writes it directly.

Either way the C code is unchanged. `struct ptp_servo_io` is two callbacks, read and write, and only
those change. Which way depends on how hft05's U55C is set up (`xbutil examine` shows whether it runs an XRT shell).
Group 26 already drives the CMAC on a U55C (raw Ethernet out). Their flow is the template to follow.

**Lab setup (from the professor):** hft05 holds both the U55C and a Mellanox NIC. One 100G Mellanox port
is cabled directly to the U55C's second QSFP port. The lab's Vivado is 2024.2 (`/tools/Xilinx/Vivado/2024.2`).
`hw/ip.tcl` pins no IP versions, so it should run there unchanged. This repo was developed on 2022.2.

## Facts this is built on (checked, not assumed)

From the CMAC IP in Vivado 2022.2 (`cmac_usplus` 3.1), its generated example design and PG203:

- **Timestamp format**: 80 bits = 48-bit seconds | 32-bit nanoseconds, the same as our clock's
  `ctl_*_systemtimerin` (AMD's RX adjust logic rolls ns over at 10^9 into the seconds field).
- **Clock domains**: `ctl_tx_systemtimerin` is in the TX clock domain. PG203: "The RX system timer input
  must be in lane 0 of the RX SerDes clock domain". That is `gt_rxusrclk2`, exactly what
  Sathya's `ptp_cmac_clock` already does. The example drives the CMAC's `rx_clk` from `gt_txusrclk2`,
  so the RX stream and both timestamps arrive in the TX clock domain. We do the same.
- **Two-step TX**: `tx_ptp_1588op_in = 2` and `tx_ptp_tag_field_in` are sampled at SOP. The timestamp
  comes back on `tx_ptp_tstamp_out` with the same tag (`tx_ptp_tstamp_tag_out`).
- **RX timestamp**: `rx_ptp_tstamp_out` has no valid strobe. It is read on the frame's last beat
  (AMD's adjust module captures it with `tlast & tvalid`).
- **QSFP mapping**: `hw/ip.tcl` takes the port: QSFP0 = core `CMACE4_X0Y3` on GT quad X0Y24–X0Y27,
  QSFP1 = `CMACE4_X0Y4` on X0Y28–X0Y31, the usual U55C pairing in AMD's networking examples. The IP
  accepts either quad on either core, so it can't confirm this. **Check against the U55C board XDC or
  group 26's working design.** In hft05 the Mellanox is cabled to the U55C's *second* port, which is
  probably QSFP1 (`-tclargs 1`).
- **License**: without the `cmac_usplus` key, Vivado runs the CMAC under a "Design_Linking" license,
  so synthesis and implementation work locally. Only bitstream generation needs the key. The lab's
  license server has `cmac_usplus`: set `XILINXD_LICENSE_FILE=2100@<server>`, as the professor posted.
  No personal license is needed.

## Behavior

- **RX**: frames whose EtherType passes `MB_FILTER` (default: PTP 0x88F7 and probes 0x88B5; IPv4/IPv6/all
  optional; one 802.1Q tag skipped) are stored with their timestamp and clock generation in a
  4-frame FIFO. The first 128 bytes are kept, with the full length and a truncated flag. A full FIFO drops
  and counts. A bad FCS (`tuser`) drops the frame.
- **TX**: up to 128 bytes. Short frames are zero-padded to 60 (the CMAC adds the FCS). `TX_CTRL[16]` asks
  for a two-step timestamp, returned with `TX_TAG` in a 4-entry FIFO.
- **Generations**: a timestamp taken within 512 cycles (1.6 µs) of a clock step reports generation
  0xFFFF_FFFF. That never matches the clock, so the firmware drops it: the RX time-of-day copy follows a step
  a few cycles late, and a timestamp from that window would mix two generations.
- **Link bring-up** (as in AMD's example): RX enabled after reset. While RX is not aligned, TX sends
  remote fault only. Once aligned, TX is enabled. The core is reset only by the board reset or the GT TX path,
  never by the RX path, so the time of day survives an unplugged cable.

## Verification

- `tb_ptp_nic_core` (11 tests): padding, two-beat frames, back-pressure, filter and VLAN, truncation, bad
  FCS, both FIFOs overflowing in order, busy/bad-length rejects, TX timestamp tags and values, and the
  generation guard around a real clock step. Five deliberate bugs were each caught: wrong padding, swapped
  EtherType bytes, RX timestamp taken on the wrong beat, no generation guard, and the second beat
  overwriting the first.
- `tb_mac_drv_cosim`: the C driver sends a Delay_Req built by `ptp_wire`, gets its TX timestamp,
  receives it back through the RX path and decodes it. RX − TX = 309 ns for the model's 100-cycle loop
  (310 ns). It also covers filtering, a 128-byte two-beat frame, and the BUSY / BAD_LENGTH errors.
- `tb_client_cosim`: the whole slave (`ptp_client`, with the drivers, `ptp_exchange`, `ptp_wire`
  and `sync_probe`) against the real core and a two-step E2E master. The master is 1000.5 s ahead and the board's
  oscillator is +10 ppm off. Over 14 exchanges at 100 µs: the first sample steps the clock, the servo
  learns −10 ppm, and the offset settles at ≈5 ns. The delay reads 309 ns for a 310 ns link, both probes are echoed with
  RX and TX timestamps, an Announce is ignored in software, and IPv4 is filtered in hardware.
- All earlier testbenches and the servo co-simulation still pass.

## Build results (out of context, real CMAC, Vivado 2022.2)

`hw/build_subsystem.tcl`: synthesis + place + route of `ptp_cmac_subsystem` on the U55C part
(xcu55c-fsvh2892-2L-e), QSFP0 placement, AXI4-Lite bus at 300 MHz.

| | |
|---|---|
| Setup WNS | **+0.142 ns** (CMAC TX clock, 322 MHz). RX SerDes clock +0.623, AXI-Lite +2.216, init_clk +8.379 |
| Hold WHS | **+0.010 ns** |
| Resources | 7,404 LUTs (0.57 %), 7,748 FFs (0.30 %), 20 DSPs, 0 BRAM, 1 CMACE4, 4 GTYE4 |
| CDC | No unsafe crossings of ours. One "critical" CDC-10: the CMAC's registered `usr_tx_reset` goes through the IP's output LUT into our async-assert/sync-release reset synchronizer. That's benign, since a single-input LUT on a flop output cannot glitch. One CDC-26 inside the GT wizard's own reset logic. The CDC-15 warnings are the intended enable-qualified time-of-day crossings |

The 0.142 ns of setup margin is thin. A board-level build with the shell or other logic placed
around it could close tighter or looser: check timing again in the real wrapper.

## Open items before the board

1. **Board wrapper**: done as a Vitis RTL kernel (`hw/vitis/`): hft05's U55C runs the XRT shell `base_3`, and the
   Mellanox is on QSFP1 (confirmed by the professor). The platform's connectivity names still need checking with
   `platforminfo` on hft05 before the first build. Steps: [hft05_bringup.md](hft05_bringup.md).
2. **RX timestamp lane correction**: PG203 has user logic correct `rx_ptp_tstamp_out` by the PCS-lane
   alignment fill (a few ns). AMD's example has a module for it. Raw timestamps are fine for bring-up.
   Add the correction before quoting few-ns accuracy.
3. **Byte order**: the mailbox assumes AXI4-Stream order (first byte in `tdata[7:0]`). The first loopback
   on the board confirms it (the EtherType filter would reject everything otherwise).
4. **RS-FEC must match the Mellanox side**: the subsystem enables it (`RSFEC` parameter). On the
   master: `ethtool --show-fec <iface>`, and `ethtool --set-fec <iface> encoding rs` (or turn both off).
   Force 100G with auto-negotiation off (`ethtool -s <iface> speed 100000 autoneg off`), since the CMAC has no AN/LT.
5. **Near-end loopback for a first test without the master**: `gt_loopback = 3'b010` (PMA) loops TX
   to RX inside the GT. The firmware can then send itself a frame, like the co-simulation does.
6. **The CMAC license**: use the lab license server (above).
7. Sathya's Linux checks (`sim/run_open_source_checks.sh`) lint `rtl/*.sv` with Verilator, which isn't
   installed on this machine: run it once on Linux.
