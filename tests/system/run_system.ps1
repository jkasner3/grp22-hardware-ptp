# End-to-end system simulation: PTP master + link + CMAC timestamping + firmware
# (DPI-C) + servo/clock RTL, closed loop. See tests/system/tb_ptp_system.sv.
#
#   powershell -ExecutionPolicy Bypass -File tests\system\run_system.ps1 [-Scenario <name>[,<name>...]] [-Quick]
#
#   direct  board osc +80 ppm, 50 ns each way, 0-2 ns jitter; probe capture scored
#   tc      board osc -120 ppm, transparent clock (0.2-5 us residence in correctionField),
#           master time jumps 1 ms mid-run -> one re-step; probe capture scored
#   asym    board osc +40 ppm, 80 ns master->board / 40 ns back: the board settles
#           20 ns behind, which neither PTP nor the probes' midpoint can see; the
#           testbench checks the true error is -20 ns, bound mode checks it is in bounds
#   all     (default) all three, in parallel
#
# -Quick runs 16 Syncs per scenario (~1.5 min) instead of 45 (~3 min); scenarios run in parallel.
# Outputs per scenario in tests/system/build/<name>/: xsim.log, samples.csv (servo),
# truth.csv (real board error per Sync interval), master.csv + board.csv (probes).
# Needs Vivado (VIVADO_BIN, default C:\Xilinx\Vivado\2022.2\bin) and Python 3.
param([string[]]$Scenario = @("all"), [switch]$Quick)

$ErrorActionPreference = "Stop"
$bin = if ($env:VIVADO_BIN) { $env:VIVADO_BIN } else { "C:\Xilinx\Vivado\2022.2\bin" }
$root = Resolve-Path (Join-Path $PSScriptRoot "..\..")
$build = Join-Path $PSScriptRoot "build"

$scenarios = [ordered]@{
    direct = @("PPM=80", "D_MS=50", "D_SM=50")
    tc     = @("PPM=-120", "D_MS=50", "D_SM=50", "TC=1", "JUMP_AT=25", "JUMP_NS=1000000",
               "STEP_THRESH=100000", "EXPECT_STEPS=2", "SETTLE=30")
    asym   = @("PPM=40", "D_MS=80", "D_SM=40")
}
$Scenario = @($Scenario | ForEach-Object { $_ -split "," } | Where-Object { $_ })
if ($Scenario -contains "all") { $Scenario = @($scenarios.Keys) }
foreach ($s in $Scenario) { if (-not $scenarios.Contains($s)) { throw "Unknown scenario '$s'" } }

Remove-Item -Recurse -Force $build -ErrorAction SilentlyContinue
New-Item -ItemType Directory -Force $build | Out-Null
Push-Location $build
try {
    # xsc must not have all output streams redirected (xsc "Internal Error"): pipe instead.
    # Its compiler warnings arrive on stderr, so don't let them stop the script.
    $fw = @("ptp_wire.c", "ptp_exchange.c", "ptp_servo_drv.c", "sync_probe.c") | ForEach-Object { Join-Path $root "firmware\$_" }
    $ErrorActionPreference = "Continue"
    $out = & "$bin\xsc.bat" (Join-Path $PSScriptRoot "ptp_system_fw.c") @fw 2>&1 | ForEach-Object { "$_" }
    $ErrorActionPreference = "Stop"
    $out | Out-File xsc.out
    if ($LASTEXITCODE -ne 0) { $out; throw "xsc failed" }
    $rtl = @(Get-ChildItem (Join-Path $root "rtl\*.sv") | ForEach-Object FullName)
    & "$bin\xvlog.bat" -sv @rtl (Join-Path $PSScriptRoot "tb_ptp_system.sv") | Out-File xvlog.out
    if ($LASTEXITCODE -ne 0) { Get-Content xvlog.out; throw "xvlog failed" }
    # One snapshot per scenario: parallel xsim runs of one snapshot share their
    # runtime arguments (the last one started wins).
    foreach ($s in $Scenario) {
        & "$bin\xelab.bat" tb_ptp_system -sv_lib dpi -s "system_$s" | Out-File "xelab_$s.out"
        if ($LASTEXITCODE -ne 0) { Get-Content "xelab_$s.out"; throw "xelab failed" }
    }

    # One xsim per scenario, in parallel. Plusargs go through an options file
    # (xsim.bat splits arguments at '=').
    $procs = @{}
    foreach ($s in $Scenario) {
        $dir = Join-Path $build $s
        New-Item -ItemType Directory -Force $dir | Out-Null
        # $value$plusargs takes the first match, so merge overrides by key.
        $kv = [ordered]@{}
        $over = @($scenarios[$s]) + @("OUT=$($dir -replace '\\','/')")
        if ($Quick) { $over += @("N_SYNC=16", "SETTLE=9", "PROBE_FROM=13") }
        if ($Quick -and $s -eq "tc") { $over += @("JUMP_AT=10", "SETTLE=10") }
        foreach ($a in $over) { $k, $v = $a -split "=", 2; $kv[$k] = $v }
        ($kv.Keys | ForEach-Object { "-testplusarg $_=$($kv[$_])" }) + @("-log $($dir -replace '\\','/')/xsim.log") |
            Set-Content -Encoding ascii (Join-Path $dir "opts.f")
        $procs[$s] = Start-Process -FilePath "$bin\xsim.bat" -ArgumentList @("system_$s", "-R", "-f", "$s/opts.f") `
            -WorkingDirectory $build -NoNewWindow -PassThru -RedirectStandardOutput "$dir\stdout.txt" -RedirectStandardError "$dir\stderr.txt"
        Write-Host "started $s"
    }
    $procs.Values | ForEach-Object { $_.WaitForExit() }

    $failed = @()
    foreach ($s in $Scenario) {
        $dir = Join-Path $build $s
        $log = Get-Content (Join-Path $dir "xsim.log")
        Write-Host "`n==== $s ====" -ForegroundColor Cyan
        $log | Where-Object { $_ -match '^\[system\]|^\[result\]|^FAIL|Fatal|ALL TESTS|fw: .*(failed|STEP|init)' } | Write-Host
        $ok = ($log -join "`n") -match "ALL TESTS PASSED"
        # Score the probe capture with the lab tool, both modes
        $n = @(Get-Content (Join-Path $dir "master.csv")).Count - 1
        foreach ($mode in @(@("bound", 100), @("symmetric", 10))) {
            $r = & python (Join-Path $root "verify\score.py") (Join-Path $dir "master.csv") (Join-Path $dir "board.csv") `
                     --count $n --tolerance-ns $mode[1] --mode $mode[0] 2>&1
            $code = $LASTEXITCODE
            $j = $null; try { $j = ($r -join "`n") | ConvertFrom-Json } catch {}
            if ($j) {
                "  score.py {0,-9} tol {1,3} ns: {2,-12} {3} probes, mean {4:+0.00;-0.00} ns, peak |mid| {5:0.0} ns, worst bound {6} ns" -f `
                    $mode[0], $mode[1], $j.result, $j.complete, $j.mean_signed_offset_ns, $j.peak_abs_offset_ns, $j.worst_bound_ns | Write-Host
            } else { Write-Host "  score.py $($mode[0]): $r" }
            # asym: the symmetric score is blind to the 20 ns asymmetry by design, so it
            # is expected to PASS while the real error is -20 ns; bound mode must PASS.
            if ($code -ne 0) { $ok = $false }
        }
        if ($ok) { Write-Host "PASS: $s" -ForegroundColor Green } else { Write-Host "FAIL: $s" -ForegroundColor Red; $failed += $s }
    }
    if ($failed) { Write-Host "`nFAILED: $($failed -join ', ')" -ForegroundColor Red; exit 1 }
    Write-Host "`nAll $($Scenario.Count) system scenarios passed" -ForegroundColor Green
} finally { Pop-Location }
