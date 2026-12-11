param(
    [ValidateRange(1, 65535)]
    [int]$Port = 8090,
    [ValidateRange(0, 10000)]
    [int]$Targets = 6,
    [string]$Scenario = 'port_approach',
    [ValidateSet('route', 'scripted', 'experimental')]
    [string]$NavMode,
    [ValidateRange(0, 2147483647)]
    [int]$Duration = 0
)

$ErrorActionPreference = 'Stop'
$root = $PSScriptRoot
$supervisor = Join-Path $root 'bin\nereus_supervisor.exe'
$required = @(
    'bin\nereus_supervisor.exe', 'bin\nereus_telemetry.exe', 'bin\nereus_estimator.exe',
    'bin\nereus_neural.exe', 'bin\nereus_predictor.exe', 'bin\nereus_collision.exe',
    'bin\nereus_rt_cli.exe', 'visualization\index.html', 'visualization\app.js',
    'visualization\style.css'
)
foreach ($file in $required) {
    if (-not (Test-Path -LiteralPath (Join-Path $root $file) -PathType Leaf)) {
        throw "Required NEREUS RT file missing: $file. Re-extract the full ZIP to '$root'."
    }
}
foreach ($file in @('griffith_manifest.json', 'griffith_runtime_config.json', 'nereus_griffith.nrtw')) {
    if (-not (Test-Path -LiteralPath (Join-Path $root "models\$file") -PathType Leaf)) {
        Write-Warning "Missing models\$file. Neural inference will be unavailable. Re-extract the full ZIP."
    }
}
if (-not (Test-Path -LiteralPath (Join-Path $env:SystemRoot 'System32\ucrtbase.dll') -PathType Leaf)) {
    throw 'Windows Universal CRT (ucrtbase.dll) is missing. Update or repair your Windows installation.'
}
$priorNamespace = $env:NEREUS_RT_NS
if (-not $priorNamespace) {
    $env:NEREUS_RT_NS = "release_$PID"
}

try {
    $navArgs = if ($NavMode) { @('--nav-mode', $NavMode) } else { @() }
    & $supervisor --asset-root $root --viz-dir (Join-Path $root 'visualization') --http-port $Port `
        --targets $Targets --scenario $Scenario --duration $Duration @navArgs
    $supervisorExit = $LASTEXITCODE
    if ($supervisorExit -ne 0) {
        Write-Warning "NEREUS RT supervisor exited with code $supervisorExit. Check the startup messages and archive checksum."
    }
} finally {
    $env:NEREUS_RT_NS = $priorNamespace
}
exit $supervisorExit
