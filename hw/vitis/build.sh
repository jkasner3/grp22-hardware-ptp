#!/usr/bin/env bash
# Build the PTP kernel into an .xclbin for the U55C on hft05 (XRT shell base_3).
#   hw/vitis/build.sh [qsfp 0|1, default 1] [loopback]
# Takes 2-3 hours. Needs XILINXD_LICENSE_FILE (the CMAC license, from the lab server).
# Output: hw/vitis/build_qsfp<N>[_loopback]/ptp.xclbin
set -euo pipefail
QSFP=${1:-1}
MODE=${2:-}
HERE=$(cd "$(dirname "$0")" && pwd)
# Full path to the .xpfm: on hft05 the name alone resolves twice (PLATFORM_REPO_PATHS
# and the default search path both hold /opt/xilinx/platforms) and v++ refuses it.
PLATFORM=${PLATFORM:-/opt/xilinx/platforms/xilinx_u55c_gen3x16_xdma_3_202210_1/xilinx_u55c_gen3x16_xdma_3_202210_1.xpfm}
VITIS_SETTINGS=${VITIS_SETTINGS:-/tools/Xilinx/2025.1/Vitis/settings64.sh}

if [ -z "${XILINXD_LICENSE_FILE:-}" ]; then
    echo "Set XILINXD_LICENSE_FILE (port@license-server) first: the CMAC needs it for the bitstream." >&2
    exit 1
fi
source "$VITIS_SETTINGS"
source /opt/xilinx/xrt/setup.sh > /dev/null

OUT="$HERE/build_qsfp${QSFP}${MODE:+_$MODE}"
mkdir -p "$OUT" && cd "$OUT"
echo "== packaging the kernel (QSFP$QSFP ${MODE}) in $OUT"
vivado -mode batch -nojournal -log package.log -source "$HERE/package_kernel.tcl" \
       -tclargs "$QSFP" ptp_krnl.xo $MODE > package.out
grep RESULT package.out
echo "== linking (v++ -l); log: $OUT/v++.out"
v++ -l -t hw --platform "$PLATFORM" --config "$HERE/connectivity_qsfp${QSFP}.cfg" \
    --save-temps --report_level 2 --vivado.synth.jobs 8 --vivado.impl.jobs 4 \
    -o ptp.xclbin ptp_krnl.xo > v++.out 2>&1 || { tail -40 v++.out; exit 1; }
echo "== done: $OUT/ptp.xclbin"
grep -h -E "WNS|Timing constraints are (not )?met" _x/reports/link/imp/*timing_summary*routed*.rpt 2>/dev/null | head -5 || true
