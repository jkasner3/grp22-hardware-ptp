#!/usr/bin/env bash
set -euo pipefail
root="$(cd "$(dirname "$0")/.." && pwd)"
mkdir -p "$root/sim/build"
cd "$root/sim/build"
for top in tb_ptp_servo_core tb_ptp_servo_axil tb_ptp_servo_vectors tb_ptp_clock_commands tb_ptp_clock tb_ptp_clock_equiv tb_ptp_servo_clock_top tb_ptp_cmac_clock tb_ptp_cmac_clock_rxfast; do
    xvlog -sv "$root"/rtl/*.sv "$root/tb/$top.sv" > "$top.compile.log" 2>&1
    xelab -debug typical "$top" -s "${top}_snap" > "$top.elab.log" 2>&1
    xsim "${top}_snap" -R | tee "$top.sim.log"
    grep -q 'ALL TESTS PASSED' "$top.sim.log"
done
