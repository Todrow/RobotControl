param(
    [string]$MsysRoot = 'C:/msys64/ucrt64',
    [ValidatePattern('^[R-Z]$')][string]$Drive = 'R',
    [switch]$ControlOnly,
    [switch]$Launch,
    [switch]$Push
)

$ErrorActionPreference = 'Stop'
$buildName = if ($ControlOnly) { 'build-control' } else { 'build-windows' }
$buildRobot = if ($ControlOnly) { 'OFF' } else { 'ON' }

if ($Push) {
    $branch = & git -C $PSScriptRoot symbolic-ref --quiet --short HEAD
    if ($LASTEXITCODE -ne 0) { throw 'Check out a branch before publishing.' }
    $revision = & git -C $PSScriptRoot rev-parse HEAD
    if ($LASTEXITCODE -ne 0) { throw 'Cannot read the revision to publish.' }
    $changes = & git -C $PSScriptRoot status --porcelain
    if ($LASTEXITCODE -ne 0 -or $changes) { throw 'Commit the source changes before using -Push.' }
}

if (-not $PSBoundParameters.ContainsKey('MsysRoot') -and -not (Test-Path "$MsysRoot/bin/g++.exe")) {
    $workspaceMsys = Join-Path $PSScriptRoot 'build-toolchain/msys64/ucrt64'
    if (Test-Path "$workspaceMsys/bin/g++.exe") { $MsysRoot = $workspaceMsys }
}
$MsysRoot = $ExecutionContext.SessionState.Path.GetUnresolvedProviderPathFromPSPath($MsysRoot).Replace('\', '/')
foreach ($tool in 'g++.exe', 'ninja.exe', 'pkg-config.exe') {
    if (-not (Test-Path "$MsysRoot/bin/$tool")) {
        throw "MSYS2 UCRT64 tool $tool was not found in $MsysRoot/bin. Set -MsysRoot to the installed UCRT64 directory."
    }
}

$env:PATH = "$MsysRoot/bin;" + $env:PATH
$mapped = $false
try {
    $sourceRoot = $PSScriptRoot
    if ($PSBoundParameters.ContainsKey('Drive') -or $sourceRoot -match '[^\x00-\x7F]') {
        if (Test-Path "${Drive}:/") { throw "Drive ${Drive}: is in use; choose -Drive S (or another free drive)." }
        & subst "${Drive}:" $PSScriptRoot
        if ($LASTEXITCODE -ne 0) { throw 'Cannot create the temporary build path' }
        $mapped = $true
        $sourceRoot = "${Drive}:/"
    }
    $buildDir = Join-Path $sourceRoot $buildName
    $configureArgs = @(
        '-S', $sourceRoot, '-B', $buildDir, '-G', 'Ninja',
        "-DCMAKE_MAKE_PROGRAM=$MsysRoot/bin/ninja.exe", "-DCMAKE_CXX_COMPILER=$MsysRoot/bin/g++.exe",
        "-DCMAKE_PREFIX_PATH=$MsysRoot", '-DCMAKE_BUILD_TYPE=Release', '-DBUILD_CONTROL=ON',
        "-DBUILD_ROBOT=$buildRobot", "-DBUILD_TESTING=$buildRobot"
    )
    & cmake @configureArgs
    if ($LASTEXITCODE -ne 0) { throw 'CMake configuration failed' }
    & cmake --build $buildDir --parallel 4
    if ($LASTEXITCODE -ne 0) { throw 'Build failed' }
    if (-not $ControlOnly) {
        & ctest --test-dir $buildDir --output-on-failure
        if ($LASTEXITCODE -ne 0) { throw 'Tests failed' }
    }
} finally {
    if ($mapped) { & subst "${Drive}:" /D }
}

$executable = Join-Path $PSScriptRoot "$buildName/control.exe"
Write-Host "Built: $executable"
if (-not $ControlOnly) { Write-Host "Built: $buildName/robot.exe" }

if ($Launch -or $Push) {
    $controlProcess = Start-Process -FilePath $executable -WorkingDirectory (Split-Path $executable) -PassThru
    if ($controlProcess.WaitForExit(2000)) {
        throw "Control exited during startup (exit code $($controlProcess.ExitCode))."
    }
    Write-Host "Started control (PID $($controlProcess.Id))."
}

if ($Push) {
    $builtRevision = & git -C $PSScriptRoot rev-parse HEAD
    if ($LASTEXITCODE -ne 0 -or $builtRevision -ne $revision) { throw 'HEAD changed during the build.' }
    $changes = & git -C $PSScriptRoot status --porcelain
    if ($LASTEXITCODE -ne 0 -or $changes) { throw 'The source changed during the build.' }
    & git -C $PSScriptRoot push origin "${revision}:refs/heads/$branch"
    if ($LASTEXITCODE -ne 0) { throw "Push to origin/$branch failed." }
}
