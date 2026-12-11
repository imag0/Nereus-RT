[CmdletBinding()]
param(
    [string]$OutputDirectory,
    [ValidateRange(1, 128)]
    [int]$Jobs = 8
)

$ErrorActionPreference = 'Stop'
$root = (Resolve-Path (Join-Path $PSScriptRoot '..\..')).Path
if (-not $OutputDirectory) { $OutputDirectory = Join-Path $root 'out\windows-review' }

$project = Get-Content -Raw -LiteralPath (Join-Path $root 'CMakeLists.txt')
if ($project -notmatch 'project\(NEREUS_RT VERSION (\d+\.\d+\.\d+) ') { throw 'Cannot resolve the project version.' }
$version = $Matches[1]
$name = "NEREUS-RT-v$version-helmfish-eco-review-windows-x64"
$out = $ExecutionContext.SessionState.Path.GetUnresolvedProviderPathFromPSPath($OutputDirectory)
$stage = Join-Path $out $name
$zip = "$stage.zip"
$checksums = Join-Path $out 'SHA256SUMS.txt'
if ((Test-Path -LiteralPath $stage) -or (Test-Path -LiteralPath $zip) -or (Test-Path -LiteralPath $checksums)) {
    throw "Candidate output already exists. Choose a new output directory."
}

$target = & g++ -dumpmachine
if ($LASTEXITCODE -ne 0 -or $target -ne 'x86_64-w64-mingw32') { throw 'The review package requires x86-64 MinGW-w64 GCC.' }
$compiler = (& g++ --version | Select-Object -First 1)
$commit = & git -C $root rev-parse HEAD
if ($LASTEXITCODE -ne 0) { throw 'Could not read the Git revision.' }
$dirty = [bool](& git -C $root status --porcelain --untracked-files=normal)
if ($LASTEXITCODE -ne 0) { throw 'Could not read the Git status.' }

$buildRoot = Join-Path $root 'build\windows-review-release'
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
foreach ($directory in @('models', 'visualization')) {
    Copy-Item -LiteralPath (Join-Path $root $directory) -Destination $stage -Recurse
}
Copy-Item -LiteralPath (Join-Path $PSScriptRoot 'licenses') -Destination $stage -Recurse
foreach ($file in @('launch_demo.ps1', 'README.md')) {
    Copy-Item -LiteralPath (Join-Path $PSScriptRoot $file) -Destination $stage
}
foreach ($file in @('LICENSE', 'DISCLAIMER.md', 'THIRD_PARTY_NOTICES.md', 'KNOWN_LIMITATIONS.md', 'RELEASE_NOTES.md',
                    'docs/NEREUS_RT_1.1.1_NEURAL_IPC.md', 'docs/HELMFISH_ECO.md')) {
    Copy-Item -LiteralPath (Join-Path $root $file) -Destination $stage
}

$files = [ordered]@{}
Get-ChildItem -LiteralPath $stage -Recurse -File | Sort-Object FullName | ForEach-Object {
    $relative = $_.FullName.Substring($stage.Length + 1).Replace('\', '/')
    $files[$relative] = (Get-FileHash -LiteralPath $_.FullName -Algorithm SHA256).Hash.ToLowerInvariant()
}
$info = [ordered]@{
    version = $version
    status = 'unpublished review candidate'
    flavor = 'helmfish-eco'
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
$hash = (Get-FileHash -LiteralPath $zip -Algorithm SHA256).Hash.ToLowerInvariant()
"$hash  $name.zip" | Set-Content -LiteralPath $checksums -Encoding ascii
Write-Output $zip
