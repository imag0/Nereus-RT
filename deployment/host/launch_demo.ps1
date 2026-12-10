param(
    [ValidateRange(1, 65535)]
    [int]$Port = 8090,
    [ValidateRange(0, 10000)]
    [int]$Targets = 6,
    [string]$Scenario = 'port_approach',
    [ValidateRange(0, 2147483647)]
    [int]$Duration = 0
)

$ErrorActionPreference = 'Stop'
$root = $PSScriptRoot
$supervisor = Join-Path $root 'bin\nereus_supervisor.exe'
$priorNamespace = $env:NEREUS_RT_NS
if (-not $priorNamespace) {
    $env:NEREUS_RT_NS = "release_$PID"
}

try {
    & $supervisor --asset-root $root --viz-dir (Join-Path $root 'visualization') --http-port $Port `
        --targets $Targets --scenario $Scenario --duration $Duration
    $supervisorExit = $LASTEXITCODE
} finally {
    $env:NEREUS_RT_NS = $priorNamespace
}
exit $supervisorExit
