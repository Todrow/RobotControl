param([string]$MsysRoot = 'C:/msys64/ucrt64', [ValidatePattern('^[R-Z]$')][string]$Drive = 'R')
$ErrorActionPreference = 'Stop'
$env:PATH = "$MsysRoot/bin;" + $env:PATH
$mapped = $false
try {
    if (Test-Path "${Drive}:/") { throw "Drive ${Drive}: is in use; choose -Drive S (or another free drive)." }
    & subst "${Drive}:" $PSScriptRoot
    if ($LASTEXITCODE -ne 0) { throw 'Cannot create the temporary build path' }
    $mapped = $true
    $sourceRoot = "${Drive}:/"
    & cmake -S $sourceRoot -B "${sourceRoot}build-windows" -G Ninja "-DCMAKE_MAKE_PROGRAM=$MsysRoot/bin/ninja.exe" "-DCMAKE_PREFIX_PATH=$MsysRoot" -DCMAKE_BUILD_TYPE=Release -DBUILD_CONTROL=ON -DBUILD_ROBOT=ON -DBUILD_TESTING=ON
    if ($LASTEXITCODE -ne 0) { throw 'CMake configuration failed' }
    & cmake --build "${sourceRoot}build-windows" -j 4
    if ($LASTEXITCODE -ne 0) { throw 'Build failed' }
    & ctest --test-dir "${sourceRoot}build-windows" --output-on-failure
    if ($LASTEXITCODE -ne 0) { throw 'Tests failed' }
} finally {
    if ($mapped) { & subst "${Drive}:" /D }
}
Write-Host 'Built: build-windows/control.exe and build-windows/robot.exe'
