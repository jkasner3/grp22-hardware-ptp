# Bring-up on hft05

hft05 holds the U55C (XRT shell `xilinx_u55c_gen3x16_xdma_base_3`, XRT 2025.1) and a Mellanox
ConnectX-4 (`ens1np0`, hardware time stamps, PTP clock `/dev/ptp1`). `ens1np0` is cabled to the
U55C's **QSFP1**. The FPGA side is a Vitis RTL kernel (`hw/vitis/`). The PTP slave runs on the host
(`host/ptp_host`), and the master is linuxptp on the Mellanox. The card is shared with group 26, so
agree on a time before loading anything onto it.

```
ptp4l (master) ── ens1np0 ══ 100G cable ══ U55C QSFP1 ── CMAC ── ptp_nic_core ── XRT ── ptp_host (slave)
```

## 0. Once
```bash
echo 'export XILINXD_LICENSE_FILE=2100@<license server>' >> ~/.bashrc   # from the professor
source ~/.bashrc
git clone https://github.com/jkasner3/grp22-hardware-ptp.git ~/grp22-hardware-ptp
cd ~/grp22-hardware-ptp
```
hft05 has no `unzip`, which `v++` needs. Without root, put Ubuntu's package in `~/bin`:
```bash
cd ~ && apt download unzip && mkdir -p ~/.local/unzip && dpkg -x ~/unzip_*.deb ~/.local/unzip
mkdir -p ~/bin && cp ~/.local/unzip/usr/bin/unzip ~/bin/
echo 'export PATH=$HOME/bin:$PATH' >> ~/.bashrc && source ~/.bashrc
```
(`build.sh` handles Vivado's other missing pieces, the old `libtinfo.so.5`/`libncurses.so.5`, by
itself. The clean fix is `sudo apt install unzip libtinfo5 libncurses5`.)

The platform's interface names in `hw/vitis/connectivity_qsfp1.cfg` were checked against
`/opt/xilinx/platforms/xilinx_u55c_gen3x16_xdma_3_202210_1/hw/hw.xsa` on hft05 (QSFP1 lanes
`io_gt_qsfp1_00`, reference clock `io_clk_qsfp1_refclka_00`). The CMAC's 100 MHz init clock is requested
with `[clock] freqHz` (v++ auto-connects kernel clock pins; an explicit connect fails).
Builds use Vitis 2024.2 (`/tools/Xilinx/Vitis/2024.2`): with 2025.1 the 2022 U55C platform's
encrypted clock adapter IP failed synthesis (Synth 8-5809).

## 1. Build the kernel (2–3 hours, no card needed)
```bash
nohup hw/vitis/build.sh 1 > ~/build_qsfp1.log 2>&1 &
tail -f ~/build_qsfp1.log          # Ctrl+C stops watching, not the build
```
Output: `hw/vitis/build_qsfp1/ptp.xclbin`. Optional second build for a test without the cable:
`hw/vitis/build.sh 1 loopback` (near-end PMA loopback: the board receives its own frames).

## 2. Build the host program (a minute)
```bash
cd host && make && cd ..
```

## 3. Load the kernel and look at it
```bash
host/ptp_host --xclbin hw/vitis/build_qsfp1/ptp.xclbin --info
```
Expect `"PTS2"`, `"PMB1"`, and the clock `tx valid, rx valid`. The link stays **down** until the
Mellanox side is set (step 4). Later runs use `--no-load` (keep what's on the card) instead of
`--xclbin`. Reloading resets the kernel, including its clock.

## 4. Mellanox side (needs root: the professor, or sudo for these commands)
The CMAC has no auto-negotiation and uses RS-FEC:
```bash
sudo ethtool -s ens1np0 speed 100000 duplex full autoneg off
sudo ethtool --set-fec ens1np0 encoding rs
ethtool ens1np0 | grep -E "Speed|Link detected"      # 100000Mb/s, yes
host/ptp_host --no-load --info                        # link UP
host/ptp_host --no-load --selftest                    # a TX timestamp comes back
```

## 5. Run PTP
Terminal 1, the master:
```bash
sudo ptp4l -i ens1np0 -f host/ptp4l_master.cfg -m
```
It should print `assuming the grand master role` after a few seconds. Instead of sudo, a self-built
linuxptp (`git clone https://github.com/richardcochran/linuxptp && make`) runs as a regular user once
it has the capabilities: `sudo setcap cap_net_raw,cap_net_admin+ep ./ptp4l`, plus read/write on
`/dev/ptp1`. If `serverOnly` is rejected (older linuxptp), use `masterOnly 1`.

Terminal 2, the slave:
```bash
mkdir -p ~/logs && host/ptp_host --no-load -o ~/logs -t 600
```
Expect one `STEP` sample (the FPGA clock jumps to the master's time), then the offset shrinking to
tens of ns within a minute, with `locked` set and the delay steady. Logs: `~/logs/samples.csv` (one line
per sample) and `~/logs/board.csv` (probe timestamps for `verify/`).

## When something is wrong
| Symptom | Check |
|---|---|
| `--info`: XRT error / kernel not found | the `.xclbin` loaded (`xrt-smi examine`), and no other user has the card |
| IDs not `PTS2` / `PMB1` | wrong `.xclbin`, or the register window is not reaching the core |
| Clock `INVALID` | no GT clocks: wrong reference clock in the connectivity file, or the GTs did not come out of reset |
| Link down, Mellanox link up/down flapping | FEC mismatch (`ethtool --show-fec ens1np0`), auto-negotiation still on |
| Link down, no carrier at all | wrong QSFP cage (QSFP0 vs 1), or the reference clock is the wrong one (156.25 vs 161.13 MHz) |
| Link up, `--selftest` gives no TX timestamp | CMAC TX not enabled: is RX aligned (link UP)? |
| ptp4l runs, `frames 0` | byte order in the mailbox (`tdata[7:0]` = first byte assumed), or the EtherType filter. Try `ptp4l` with `-m` and watch for `timed out while polling for tx timestamp` |
| Frames arrive, no samples (`timeouts` rising) | Delay_Req not answered: the master must use E2E, L2 and domain 0, and see our Delay_Req (`tcpdump -i ens1np0 ether proto 0x88f7`, needs root) |
