# Driver-vs-RTL co-simulation: firmware/ptp_servo_drv.c runs inside xsim (DPI-C)
# against rtl/ptp_servo_clock_top.sv. Needs Vivado (xsc/xvlog/xelab/xsim) and the
# RTL from joe/servo-rtl (register map "PTS2").
#
#   powershell -ExecutionPolicy Bypass -File tests\cosim\run_cosim.ps1 [-Rtl <dir with *.sv>]
#
# -Rtl defaults to <repo>\rtl (once joe/servo-rtl is merged). Set $env:VIVADO_BIN if
# Vivado is not at C:\Xilinx\Vivado\2022.2\bin.
param([string]$Rtl = "")

$ErrorActionPreference = "Stop"
$bin = if ($env:VIVADO_BIN) { $env:VIVADO_BIN } else { "C:\Xilinx\Vivado\2022.2\bin" }
$root = Resolve-Path (Join-Path $PSScriptRoot "..\..")
if (-not $Rtl) { $Rtl = Join-Path $root "rtl" }
$rtlFiles = @(Get-ChildItem (Join-Path $Rtl "*.sv") -ErrorAction SilentlyContinue | ForEach-Object FullName)
if (-not $rtlFiles) { throw "No RTL in '$Rtl'. Pass -Rtl <path to joe/servo-rtl checkout>\rtl." }

$build = Join-Path $PSScriptRoot "build"
Remove-Item -Recurse -Force $build -ErrorAction SilentlyContinue
New-Item -ItemType Directory -Force $build | Out-Null
Push-Location $build
try {
    # xsc must not have all output streams redirected (xsc "Internal Error"): pipe instead.
    $out = & "$bin\xsc.bat" (Join-Path $PSScriptRoot "servo_drv_cosim.c") (Join-Path $root "firmware\ptp_servo_drv.c") 2>&1
    $out | Out-File xsc.out
    if ($LASTEXITCODE -ne 0) { $out; throw "xsc failed" }
    & "$bin\xvlog.bat" -sv @rtlFiles (Join-Path $PSScriptRoot "tb_servo_drv_cosim.sv") | Out-File xvlog.out
    if ($LASTEXITCODE -ne 0) { Get-Content xvlog.out; throw "xvlog failed" }
    & "$bin\xelab.bat" tb_servo_drv_cosim -sv_lib dpi -s cosim | Out-File xelab.out
    if ($LASTEXITCODE -ne 0) { Get-Content xelab.out; throw "xelab failed" }
    $sim = & "$bin\xsim.bat" cosim -R 2>&1
    $sim | Out-File xsim.out
    $sim | Where-Object { $_ -match '^\[|FAIL|clock now|driver made|ALL TESTS|Fatal' } | Write-Host
    if (-not (($sim -join "`n") -match "ALL TESTS PASSED")) { Write-Host "COSIM FAILED" -ForegroundColor Red; exit 1 }
    Write-Host "PASS: tb_servo_drv_cosim" -ForegroundColor Green
} finally { Pop-Location }
