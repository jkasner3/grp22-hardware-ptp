# Kept for compatibility: the full regression now lives in run_sim.ps1.
#   powershell -ExecutionPolicy Bypass -File sim\run_integrated_sim.ps1 [-Which <name>]
param([string[]]$Which = @("all"))
& (Join-Path $PSScriptRoot "run_sim.ps1") -Which $Which
exit $LASTEXITCODE
