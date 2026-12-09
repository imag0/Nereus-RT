param(
    [ValidateSet("stability", "stress")]
    [string]$Mode = "stability",
    [double]$Hours = 10.0,
    [int]$Port = 8096
)

$ErrorActionPreference = 'Stop'
$root = Split-Path -Parent $PSScriptRoot
Write-Host "Launching NEREUS RT $Hours-hour $Mode endurance run..." -ForegroundColor Cyan
python (Join-Path $root "tools\endurance_runner.py") --mode $Mode --hours $Hours --port $Port
