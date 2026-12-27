param([switch]$Demo)
$ErrorActionPreference = 'Stop'
$opsMonitorScript = Join-Path $PSScriptRoot 'ops_monitor\app.py'
if ($Demo) {
    & python $opsMonitorScript --demo
} else {
    & python $opsMonitorScript
}
exit $LASTEXITCODE
