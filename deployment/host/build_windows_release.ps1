[CmdletBinding()]
param(
    [string]$OutputDirectory,
    [ValidateRange(1, 128)]
    [int]$Jobs = 8
)

$ErrorActionPreference = 'Stop'
$root = (Resolve-Path (Join-Path $PSScriptRoot '..\..')).Path
if (-not $OutputDirectory) { $OutputDirectory = Join-Path $root 'out\release' }

$project = Get-Content -Raw -LiteralPath (Join-Path $root 'CMakeLists.txt')
if ($project -notmatch 'project\(NEREUS_RT VERSION (\d+\.\d+\.\d+) ') { throw 'Cannot resolve the project version.' }
$version = $Matches[1]
$name = "NEREUS-RT-v$version-windows-x64"
$out = $ExecutionContext.SessionState.Path.GetUnresolvedProviderPathFromPSPath($OutputDirectory)
$stage = Join-Path $out $name
$zip = "$stage.zip"
if ((Test-Path -LiteralPath $stage) -or (Test-Path -LiteralPath $zip)) {
    throw "Release output already exists. Choose a new output directory."
}

$target = & g++ -dumpmachine
if ($LASTEXITCODE -ne 0 -or $target -ne 'x86_64-w64-mingw32') { throw 'The release package requires x86-64 MinGW-w64 GCC.' }
$compiler = (& g++ --version | Select-Object -First 1)
$commit = & git -C $root rev-parse HEAD
if ($LASTEXITCODE -ne 0) { throw 'Could not read the Git revision.' }
$dirty = [bool](& git -C $root status --porcelain --untracked-files=normal)
if ($LASTEXITCODE -ne 0) { throw 'Could not read the Git status.' }
if ($dirty) { throw 'Build the release from a clean Git checkout.' }

$buildRoot = Join-Path $root ('build\windows-package-' + [guid]::NewGuid().ToString('N'))
$options = @('-DCMAKE_CXX_COMPILER=g++', '-DCMAKE_BUILD_TYPE=Release', '-DCMAKE_CXX_FLAGS=-march=x86-64 -mtune=generic',
             '-DNEREUS_RT_BUILD_VALIDATION=OFF', '-DNEREUS_RT_BUILD_TESTS=OFF', '-DNEREUS_RT_BUILD_BENCHMARKS=OFF')
& cmake -S $root -B $buildRoot -G Ninja @options
if ($LASTEXITCODE -ne 0) { throw 'Windows release configuration failed.' }
& cmake --build $buildRoot --parallel $Jobs
if ($LASTEXITCODE -ne 0) { throw 'Windows release build failed.' }

New-Item -ItemType Directory -Path (Join-Path $stage 'bin') -Force | Out-Null
$binaries = @('nereus_supervisor', 'nereus_telemetry', 'nereus_estimator', 'nereus_neural',
              'nereus_predictor', 'nereus_collision', 'nereus_rt_cli')
foreach ($exe in $binaries) {
    Copy-Item -LiteralPath (Join-Path $buildRoot "$exe.exe") -Destination (Join-Path $stage 'bin')
}
$modelFiles = @('griffith_manifest.json', 'griffith_runtime_config.json', 'nereus_griffith.nrtw',
                'open_baseline_manifest.json', 'open_runtime_config.json', 'nereus_open_baseline.nrtw')
$visualizationFiles = @('index.html', 'app.js', 'style.css')
New-Item -ItemType Directory -Path (Join-Path $stage 'models'), (Join-Path $stage 'visualization') | Out-Null
foreach ($file in $modelFiles) {
    Copy-Item -LiteralPath (Join-Path $root "models\$file") -Destination (Join-Path $stage 'models')
}
foreach ($file in $visualizationFiles) {
    Copy-Item -LiteralPath (Join-Path $root "visualization\$file") -Destination (Join-Path $stage 'visualization')
}
Copy-Item -LiteralPath (Join-Path $PSScriptRoot 'licenses') -Destination $stage -Recurse
foreach ($file in @('launch_demo.ps1', 'README.md')) {
    Copy-Item -LiteralPath (Join-Path $PSScriptRoot $file) -Destination $stage
}
foreach ($file in @('LICENSE', 'DISCLAIMER.md', 'THIRD_PARTY_NOTICES.md', 'KNOWN_LIMITATIONS.md', 'RELEASE_NOTES.md',
                    'CHANGELOG.md', 'docs/NEREUS_RT_1.1.1_NEURAL_IPC.md', 'docs/HELMFISH_ECO.md')) {
    Copy-Item -LiteralPath (Join-Path $root $file) -Destination $stage
}

$files = [ordered]@{}
Get-ChildItem -LiteralPath $stage -Recurse -File | Sort-Object FullName | ForEach-Object {
    $relative = $_.FullName.Substring($stage.Length + 1).Replace('\', '/')
    $files[$relative] = (Get-FileHash -LiteralPath $_.FullName -Algorithm SHA256).Hash.ToLowerInvariant()
}
$info = [ordered]@{
    version = $version
    status = 'release build'
    commit = $commit
    dirty = $dirty
    platform = 'windows-x64'
    compiler = $compiler
    target = $target
    configuration = 'CMake Release, Ninja, -march=x86-64 -mtune=generic'
    test_delay_hooks = $false
    files_sha256 = $files
}
$info | ConvertTo-Json -Depth 4 | Set-Content -LiteralPath (Join-Path $stage 'BUILD-INFO.json') -Encoding ascii
Compress-Archive -LiteralPath $stage -DestinationPath $zip
Write-Output $zip
