param(
    [ValidateSet("core","axil","commands","clock","integrated","cdc","all")]
    [string]$Which = "all"
)

$ErrorActionPreference = "Stop"

$bin = if ($env:VIVADO_BIN) {
    $env:VIVADO_BIN
} else {
    "C:\Xilinx\Vivado\2022.2\bin"
}

$root = Split-Path -Parent $PSScriptRoot
$build = Join-Path $PSScriptRoot "build"

foreach ($tool in @("xvlog.bat","xelab.bat","xsim.bat")) {
    if (-not (Test-Path (Join-Path $bin $tool))) {
        throw "Missing Vivado executable: $tool. Check VIVADO_BIN."
    }
}

New-Item -ItemType Directory -Force $build | Out-Null

$tbs = @{
    core       = "tb_ptp_servo_core"
    axil       = "tb_ptp_servo_axil"
    commands   = "tb_ptp_clock_commands"
    clock      = "tb_ptp_clock"
    integrated = "tb_ptp_servo_clock_top"
    cdc        = "tb_ptp_cmac_clock"
}

$run = if ($Which -eq "all") {
    @("core","axil","commands","clock","integrated","cdc")
} else {
    @($Which)
}

Push-Location $build

try {
    $rtl = Get-ChildItem (Join-Path $root "rtl\*.sv") |
        ForEach-Object FullName

    foreach ($k in $run) {
        $top = $tbs[$k]

        Write-Host "===== $top =====" -ForegroundColor Cyan

        & "$bin\xvlog.bat" -sv @rtl `
            (Join-Path $root "tb\$top.sv") |
            Out-File "$top.compile.log"

        if ($LASTEXITCODE -ne 0) {
            Get-Content "$top.compile.log"
            throw "Compilation failed: $top"
        }

        & "$bin\xelab.bat" -debug typical `
            $top -s "${top}_snap" |
            Out-File "$top.elab.log"

        if ($LASTEXITCODE -ne 0) {
            Get-Content "$top.elab.log"
            throw "Elaboration failed: $top"
        }

        $out = & "$bin\xsim.bat" "${top}_snap" -R
        $simExit = $LASTEXITCODE

        $out | Out-File "$top.sim.log"
        $out | Write-Host

        if ($simExit -ne 0) {
            throw "Simulation failed: $top"
        }

        if (($out -join "`n") -notmatch "ALL TESTS PASSED") {
            throw "Pass marker missing: $top"
        }

        Write-Host "PASS: $top" -ForegroundColor Green
    }

    Write-Host "ALL SELECTED TESTBENCHES PASSED" `
        -ForegroundColor Green

} finally {
    Pop-Location
}
