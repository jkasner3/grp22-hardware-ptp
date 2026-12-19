# Run the project's testbenches with Vivado's simulator (xsim).
#
# Usage (from the repo root):
#   powershell -ExecutionPolicy Bypass -File sim\run_sim.ps1 [-Which <name>[,<name>...]]
#
#   all (default) | core | axil | vectors | commands | clock | clock_equiv | integrated | cdc | cdc_rxfast | nic
#
# Set $env:VIVADO_BIN if Vivado is not at C:\Xilinx\Vivado\2022.2\bin.
# If Python is on PATH, the RTL-vs-model vector file is first checked for staleness
# (model/gen_servo_vectors.py --check).
param([string[]]$Which = @("all"))

$ErrorActionPreference = "Stop"
$bin = if ($env:VIVADO_BIN) { $env:VIVADO_BIN } else { "C:\Xilinx\Vivado\2022.2\bin" }
$root = Split-Path -Parent $PSScriptRoot
$build = Join-Path $PSScriptRoot "build"

# Ordered: unit tests first, then integration.
$tbs = [ordered]@{
    core       = "tb_ptp_servo_core"          # servo math + closed loop
    axil       = "tb_ptp_servo_axil"          # register block
    vectors    = "tb_ptp_servo_vectors"       # RTL vs. bit-accurate Python model
    commands   = "tb_ptp_clock_commands"      # freq / step conversion
    clock      = "tb_ptp_clock"               # adjustable ToD counter
    clock_equiv = "tb_ptp_clock_equiv"        # restructured counter == original, cycle for cycle
    integrated = "tb_ptp_servo_clock_top"     # servo + clock through AXI-Lite
    cdc        = "tb_ptp_cmac_clock"          # TX->RX ToD copy, RX slower
    cdc_rxfast = "tb_ptp_cmac_clock_rxfast"   # TX->RX ToD copy, RX faster
    nic        = "tb_ptp_nic_core"            # servo + clock + frame mailbox vs. a CMAC model
}

# Under "powershell -File", "-Which a,b" arrives as one string: split it here.
$Which = @($Which | ForEach-Object { $_ -split ',' } | ForEach-Object { $_.Trim() } | Where-Object { $_ })
$run = if ($Which -contains "all") { @($tbs.Keys) } else { $Which }
foreach ($k in $run) {
    if (-not $tbs.Contains($k)) { throw "Unknown testbench '$k'. Choose from: all, $($tbs.Keys -join ', ')" }
}
foreach ($tool in @("xvlog.bat", "xelab.bat", "xsim.bat")) {
    if (-not (Test-Path (Join-Path $bin $tool))) { throw "Missing $tool in $bin. Set `$env:VIVADO_BIN." }
}

if ($run -contains "vectors") {
    $py = Get-Command python -ErrorAction SilentlyContinue
    if ($py) {
        & $py.Source -I (Join-Path $root "model\gen_servo_vectors.py") --check
        if ($LASTEXITCODE -ne 0) { throw "Vector file is stale: run python model\gen_servo_vectors.py" }
    } else {
        Write-Host "python not found: skipping vector staleness check" -ForegroundColor Yellow
    }
}

New-Item -ItemType Directory -Force $build | Out-Null
Push-Location $build
try {
    $rtl = Get-ChildItem (Join-Path $root "rtl\*.sv") | ForEach-Object FullName
    $failed = @()
    foreach ($k in $run) {
        $top = $tbs[$k]
        Write-Host "==== $top ====" -ForegroundColor Cyan
        & "$bin\xvlog.bat" -sv @rtl (Join-Path $root "tb\$top.sv") | Out-File "$top.compile.log"
        if ($LASTEXITCODE -ne 0) { Get-Content "$top.compile.log"; throw "xvlog failed: $top" }
        & "$bin\xelab.bat" -debug typical $top -s "${top}_snap" | Out-File "$top.elab.log"
        if ($LASTEXITCODE -ne 0) { Get-Content "$top.elab.log"; throw "xelab failed: $top" }
        $out = & "$bin\xsim.bat" "${top}_snap" -R
        $simExit = $LASTEXITCODE
        $out | Out-File "$top.sim.log"
        $out | Where-Object { $_ -notmatch '^(INFO|Time resolution|source |# |\*\*\*\*\*\*|  \*\*|Vivado Simulator|Copyright|Start of|Using|Built|Run|exit|$)' } | Write-Host
        if ($simExit -ne 0 -or -not (($out -join "`n") -match "ALL TESTS PASSED")) {
            Write-Host "FAIL: $top" -ForegroundColor Red
            $failed += $top
        } else {
            Write-Host "PASS: $top" -ForegroundColor Green
        }
    }
    if ($failed.Count) { Write-Host "FAILED: $($failed -join ', ')" -ForegroundColor Red; exit 1 }
    Write-Host "All $($run.Count) testbenches passed" -ForegroundColor Green
} finally { Pop-Location }
