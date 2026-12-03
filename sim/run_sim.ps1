# Run the servo testbenches with Vivado's simulator (xsim).
# Usage (from the repo root):   powershell -ExecutionPolicy Bypass -File sim\run_sim.ps1 [core|axil|all]
# Set $env:VIVADO_BIN if Vivado is not at the default path.
param([string]$Which = "all")

$ErrorActionPreference = "Stop"
$bin = if ($env:VIVADO_BIN) { $env:VIVADO_BIN } else { "C:\Xilinx\Vivado\2022.2\bin" }
$root = Split-Path -Parent $PSScriptRoot
$build = Join-Path $PSScriptRoot "build"
New-Item -ItemType Directory -Force $build | Out-Null
Push-Location $build
try {
    $rtl = Get-ChildItem (Join-Path $root "rtl\*.sv") | ForEach-Object FullName
    $tbs = @{ core = "tb_ptp_servo_core"; axil = "tb_ptp_servo_axil" }
    $run = if ($Which -eq "all") { @("core", "axil") } else { @($Which) }
    $failed = $false
    foreach ($k in $run) {
        $top = $tbs[$k]
        Write-Host "==== $top ====" -ForegroundColor Cyan
        & "$bin\xvlog.bat" -sv @rtl (Join-Path $root "tb\$top.sv") | Out-File "$top.compile.log"
        if ($LASTEXITCODE -ne 0) { Get-Content "$top.compile.log"; throw "xvlog failed" }
        & "$bin\xelab.bat" -debug typical $top -s "${top}_snap" | Out-File "$top.elab.log"
        if ($LASTEXITCODE -ne 0) { Get-Content "$top.elab.log"; throw "xelab failed" }
        $out = & "$bin\xsim.bat" "${top}_snap" -R
        $out | Out-File "$top.sim.log"
        $out | Where-Object { $_ -notmatch '^(INFO|Time resolution|source |# |\*\*\*\*\*\*|  \*\*|Vivado Simulator|Copyright|Start of|Using|Built|Run|exit|$)' } | Write-Host
        if (-not ($out -match "ALL TESTS PASSED")) { $failed = $true }
    }
    if ($failed) { Write-Host "SOME TESTS FAILED" -ForegroundColor Red; exit 1 }
    Write-Host "All testbenches passed" -ForegroundColor Green
} finally { Pop-Location }
