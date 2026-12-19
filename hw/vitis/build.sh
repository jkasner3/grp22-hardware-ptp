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
VITIS_SETTINGS=${VITIS_SETTINGS:-/tools/Xilinx/Vitis/2024.2/settings64.sh}

if [ -z "${XILINXD_LICENSE_FILE:-}" ]; then
    echo "Set XILINXD_LICENSE_FILE (port@license-server) first: the CMAC needs it for the bitstream." >&2
    exit 1
fi
set +u   # the AMD setup scripts read unset variables (e.g. PYTHONPATH in 2024.2)
source "$VITIS_SETTINGS"
source /opt/xilinx/xrt/setup.sh > /dev/null
set -u

# Ubuntu 22.04 (hft05) lacks two things Vivado/v++ need and a regular user
# cannot apt-install: the old ncurses libraries (libtinfo.so.5, libncurses.so.5) and
# unzip. Link the .so.6 libraries under the old names in a private folder; for unzip,
# see docs/hft05_bringup.md (apt download + dpkg -x into ~/bin).
if ! ldconfig -p | grep -q "libtinfo.so.5 "; then
    COMPAT="$HOME/.local/vivado-compat/lib"
    mkdir -p "$COMPAT"
    for lib in libtinfo libncurses; do
        src=$(ldconfig -p | grep -m1 "$lib.so.6 " | awk '{print $NF}' || true)
        [ -n "$src" ] && ln -sf "$src" "$COMPAT/$lib.so.5"
    done
    export LD_LIBRARY_PATH="$COMPAT:${LD_LIBRARY_PATH:-}"
fi
if ! command -v unzip > /dev/null; then
    echo "unzip not found (v++ needs it): see docs/hft05_bringup.md, step 0" >&2
    exit 1
fi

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
# v++ has exited 0 without writing the xclbin (log cut off mid-bitstream on hft05), so check.
if [ ! -s ptp.xclbin ]; then
    echo "v++ exited but ptp.xclbin is missing: see $OUT/v++_ptp.log; resume with --from_step" >&2
    exit 1
fi
echo "== done: $OUT/ptp.xclbin"
RPT=$(ls _x/link/vivado/vpl/prj/prj.runs/impl_1/*timing_summary_routed.rpt 2>/dev/null | head -1)
[ -n "$RPT" ] && grep -A3 -m1 "WNS(ns)" "$RPT" || true
