param(
    [int]$Port = 8090,
    [int]$Targets = 6,
    [string]$Scenario = "port_approach"
)

$ErrorActionPreference = 'Stop'
$root = Split-Path -Parent $PSScriptRoot
$sup = Join-Path $root 'build\windows-release\nereus_supervisor.exe'

if (-not (Test-Path $sup)) {
    throw "Build not found at $sup. Run cmake --preset windows-mingw-release && cmake --build --preset windows-mingw-release first."
}

Write-Host "Starting NEREUS RT 6-process runtime on http://127.0.0.1:$Port ..." -ForegroundColor Cyan
Write-Host "Press Ctrl+C to terminate supervisor and all child services."
& $sup --asset-root $root --viz-dir (Join-Path $root 'visualization') --http-port $Port --targets $Targets --scenario $Scenario
