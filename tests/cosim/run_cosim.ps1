# Driver-vs-RTL co-simulations: the real firmware drivers run inside xsim (DPI-C)
# against the real RTL. Needs Vivado (xsc/xvlog/xelab/xsim).
#   servo  firmware/ptp_servo_drv.c  vs rtl/ptp_servo_clock_top.sv
#   mac    firmware/ptp_mac_drv.c (+ ptp_wire.c, ptp_servo_drv.c) vs rtl/ptp_nic_core.sv
#          with a loopback CMAC model
#   client firmware/ptp_client.c (+ all firmware) vs rtl/ptp_nic_core.sv, against a
#          two-step E2E master in C: step, delay, offset, probes
#
#   powershell -ExecutionPolicy Bypass -File tests\cosim\run_cosim.ps1 [-Which servo,mac] [-Rtl <dir>]
#
# Set $env:VIVADO_BIN if Vivado is not at C:\Xilinx\Vivado\2022.2\bin.
param([string[]]$Which = @("servo", "mac", "client"), [string]$Rtl = "")

$ErrorActionPreference = "Stop"
$bin = if ($env:VIVADO_BIN) { $env:VIVADO_BIN } else { "C:\Xilinx\Vivado\2022.2\bin" }
$root = Resolve-Path (Join-Path $PSScriptRoot "..\..")
if (-not $Rtl) { $Rtl = Join-Path $root "rtl" }
$rtlFiles = @(Get-ChildItem (Join-Path $Rtl "*.sv") -ErrorAction SilentlyContinue | ForEach-Object FullName)
if (-not $rtlFiles) { throw "No RTL in '$Rtl'." }
$fw = Join-Path $root "firmware"

$runs = [ordered]@{
    servo = @{ tb = "tb_servo_drv_cosim"; c = @("servo_drv_cosim.c"); fw = @("ptp_servo_drv.c") }
    mac   = @{ tb = "tb_mac_drv_cosim";   c = @("mac_drv_cosim.c");   fw = @("ptp_mac_drv.c", "ptp_servo_drv.c", "ptp_wire.c") }
    client = @{ tb = "tb_client_cosim";   c = @("client_cosim.c");    fw = @("ptp_client.c", "ptp_mac_drv.c", "ptp_servo_drv.c", "ptp_wire.c", "ptp_exchange.c", "sync_probe.c") }
}
$Which = @($Which | ForEach-Object { $_ -split ',' } | ForEach-Object { $_.Trim() } | Where-Object { $_ })
foreach ($k in $Which) { if (-not $runs.Contains($k)) { throw "Unknown cosim '$k'. Choose from: $($runs.Keys -join ', ')" } }

$failed = @()
foreach ($k in $Which) {
    $r = $runs[$k]
    $build = Join-Path $PSScriptRoot "build\$k"
    Remove-Item -Recurse -Force $build -ErrorAction SilentlyContinue
    New-Item -ItemType Directory -Force $build | Out-Null
    Push-Location $build
    try {
        Write-Host "==== $($r.tb) ====" -ForegroundColor Cyan
        $csrc = @($r.c | ForEach-Object { Join-Path $PSScriptRoot $_ }) + @($r.fw | ForEach-Object { Join-Path $fw $_ })
        # xsc must not have all output streams redirected (xsc "Internal Error"): pipe instead.
        $prev = $ErrorActionPreference; $ErrorActionPreference = "Continue"
        $out = & "$bin\xsc.bat" @csrc 2>&1 | ForEach-Object { "$_" }
        $rc = $LASTEXITCODE
        $ErrorActionPreference = $prev
        $out | Out-File xsc.out
        if ($rc -ne 0) { $out; throw "xsc failed" }
        & "$bin\xvlog.bat" -sv @rtlFiles (Join-Path $PSScriptRoot "$($r.tb).sv") | Out-File xvlog.out
        if ($LASTEXITCODE -ne 0) { Get-Content xvlog.out; throw "xvlog failed" }
        & "$bin\xelab.bat" $r.tb -sv_lib dpi -s cosim | Out-File xelab.out
        if ($LASTEXITCODE -ne 0) { Get-Content xelab.out; throw "xelab failed" }
        $sim = & "$bin\xsim.bat" cosim -R 2>&1
        $sim | Out-File xsim.out
        $sim | Where-Object { $_ -match '^\[|^  \[|FAIL|clock now|driver made|firmware made|RX - TX|ALL TESTS|Fatal' } | Write-Host
        if (($sim -join "`n") -match "ALL TESTS PASSED") { Write-Host "PASS: $($r.tb)" -ForegroundColor Green }
        else { Write-Host "COSIM FAILED: $($r.tb)" -ForegroundColor Red; $failed += $r.tb }
    } finally { Pop-Location }
}
if ($failed) { Write-Host "FAILED: $($failed -join ', ')" -ForegroundColor Red; exit 1 }
