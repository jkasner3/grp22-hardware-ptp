# Project: IE 421 Group 22 — FPGA Hardware PTP

## What this is
A class final project (IE 421, Prof. Lariviere): a hardware PTP (IEEE 1588) module on an Alveo U55C
that timestamps Ethernet packets with the 100G CMAC and syncs the FPGA clock to a linuxptp master.
The user is Joe Kasner, who owns the **RTL clock servo and its testbench**.

## Layout
- `rtl/` — synthesizable SystemVerilog (`ptp_servo_core.sv`, `ptp_servo_axil.sv`)
- `tb/` — self-checking testbenches
- `sim/run_sim.ps1` — runs testbenches in Vivado 2022.2 xsim; `sim/synth_check.tcl` — U55C timing check
- `docs/servo.md` — servo design, conventions, register map, verification results
- `context/brief.md` — team, owners, architecture, schedule

## Preferences
- Language / tools: SystemVerilog, Vivado 2022.2 (installed at `C:\Xilinx\Vivado\2022.2`)
- Joe is strong in RTL and testbenches, less so in software
- Keep testbenches self-checking and print `ALL TESTS PASSED`; rerun `sim\run_sim.ps1` after RTL changes

## Context
Read `context/brief.md` and `docs/servo.md` at the start of a new task.
