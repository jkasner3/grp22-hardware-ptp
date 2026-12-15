#!/usr/bin/env bash
set -euo pipefail

root="$(cd "$(dirname "$0")/.." && pwd)"
cd "$root"

mkdir -p reports sim/build/verilator

for tool in verilator yosys python3 make g++; do
    command -v "$tool" >/dev/null || {
        echo "Missing dependency: $tool"
        exit 1
    }
done

verilator --version
yosys -V
python3 --version

echo
echo "===== RTL LINT ====="

verilator --lint-only --sv -Wall -Wno-fatal \
    --top-module ptp_servo_clock_top \
    rtl/*.sv 2>&1 | tee reports/final_lint.log

echo
echo "===== FUNCTIONAL REGRESSION ====="

for tb in \
    tb_ptp_servo_core \
    tb_ptp_servo_axil \
    tb_ptp_servo_vectors \
    tb_ptp_clock_commands \
    tb_ptp_clock \
    tb_ptp_clock_equiv \
    tb_ptp_servo_clock_top \
    tb_ptp_cmac_clock \
    tb_ptp_cmac_clock_rxfast
do
    echo "Running $tb"

    build="$root/sim/build/verilator/$tb"

    verilator --binary --timing --assert --sv -Wno-fatal \
        --top-module "$tb" \
        --Mdir "$build" \
        rtl/*.sv "tb/$tb.sv" \
        > "reports/${tb}_final_build.log" 2>&1

    "$build/V$tb" "+VECTORS=$root/tb/vectors/servo_core_vectors.hex" | tee "reports/${tb}_final_sim.log"

    grep -q 'ALL TESTS PASSED' \
        "reports/${tb}_final_sim.log"

    echo "PASS: $tb"
done

echo
echo "===== YOSYS COMPATIBILITY COPY ====="

python3 - <<'PY'
from pathlib import Path
import re

src = Path("rtl/ptp_servo_core.sv").read_text()

counts = {}

def convert(match):
    block = match.group(0)

    name = re.search(
        r"\b(sat_sec|sat32|clamp64)\s*\(",
        block
    )

    if name is None:
        return block

    name = name.group(1)

    block, count = re.subn(
        r"\breturn\s+([^;]+);",
        lambda m: f"{name} = {m.group(1)};",
        block
    )

    counts[name] = count
    return block

result = re.sub(
    r"\bfunction\b.*?\bendfunction\b",
    convert,
    src,
    flags=re.S
)

expected = {
    "sat_sec": 3,
    "sat32": 3,
    "clamp64": 3
}

if counts != expected:
    raise RuntimeError(
        f"Unexpected servo source: {counts}"
    )

Path("reports/ptp_servo_core_compat.sv").write_text(result)

print("Compatibility copy generated")
print("Original servo RTL unchanged")
PY

echo
echo "===== COMPATIBILITY REGRESSION ====="

build="$root/sim/build/verilator/servo_compat"

verilator --binary --timing --assert --sv -Wno-fatal \
    --top-module tb_ptp_servo_core \
    --Mdir "$build" \
    reports/ptp_servo_core_compat.sv \
    tb/tb_ptp_servo_core.sv \
    > reports/servo_compat_build.log 2>&1

"$build/Vtb_ptp_servo_core" \
    | tee reports/servo_compat_sim.log

grep -q 'ALL TESTS PASSED' reports/servo_compat_sim.log

echo
echo "===== INDEPENDENT CLOCK SYNTHESIS ====="

yosys -Q -p '
    read_verilog -sv rtl/ptp_clock.sv
    read_verilog -sv rtl/ptp_clock_commands.sv
    read_verilog -sv rtl/ptp_cmac_clock.sv
    hierarchy -check -top ptp_cmac_clock
    synth -top ptp_cmac_clock
    check -assert
    stat
' > reports/final_clock_synth.log 2>&1

echo "PASS: Independent clock synthesis"

sources="
    read_verilog -sv rtl/ptp_clock.sv;
    read_verilog -sv rtl/ptp_clock_commands.sv;
    read_verilog -sv rtl/ptp_cmac_clock.sv;
    read_verilog -sv rtl/ptp_servo_axil.sv;
    read_verilog -sv rtl/ptp_servo_clock_top.sv;
    read_verilog -sv reports/ptp_servo_core_compat.sv;
"

echo
echo "===== INTEGRATED GENERIC SYNTHESIS ====="

yosys -Q -p "
    $sources
    hierarchy -check -top ptp_servo_clock_top;
    synth -top ptp_servo_clock_top;
    check -assert;
    stat;
" > reports/final_integrated_synth.log 2>&1

echo "PASS: Integrated generic synthesis"

echo
echo "===== ULTRASCALE+ MAPPING ====="

yosys -Q -p "
    $sources
    synth_xilinx -family xcup -top ptp_servo_clock_top -noiopad;
    check -assert;
    stat;
" > reports/final_ultrascale_synth.log 2>&1

echo "PASS: UltraScale+ mapping"

echo
echo "===== RESOURCE SUMMARY ====="

for log in reports/final_*synth.log; do
    echo "$log"
    tail -n 45 "$log"
done

echo
echo "ALL OPEN-SOURCE VERIFICATION CHECKS PASSED"
echo "Physical CDC, CMAC and timing signoff remain pending."
