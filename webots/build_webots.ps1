param([string]$WebotsRoot = $env:WEBOTS_HOME,
      [string]$Output = 'webots/controllers/maze_robot/maze_robot.exe')

$ErrorActionPreference = 'Stop'
if (-not $WebotsRoot) {
    $WebotsRoot = Get-ItemProperty 'HKLM:/SOFTWARE/Microsoft/Windows/CurrentVersion/Uninstall/*',
        'HKCU:/SOFTWARE/Microsoft/Windows/CurrentVersion/Uninstall/*' -ErrorAction SilentlyContinue |
        Where-Object { $_.DisplayName -like 'Webots*' -and $_.InstallLocation } |
        Select-Object -First 1 -ExpandProperty InstallLocation
}
if (-not $WebotsRoot) { throw 'Pass -WebotsRoot with your Webots installation directory.' }

$project = Split-Path -Parent $PSScriptRoot
$include = Join-Path $WebotsRoot 'include/controller/c'
$library = Join-Path $WebotsRoot 'lib/controller'
$gcc = 'C:/msys64/ucrt64/bin/g++.exe'
if (-not (Test-Path -LiteralPath $gcc)) { throw 'MSYS2 UCRT64 GCC is required (C:/msys64/ucrt64/bin/g++.exe).' }
$env:PATH = (Split-Path -Parent $gcc) + ';' + $env:PATH
$env:WEBOTS_HOME = $WebotsRoot
Push-Location $project
try {
    # Keep the library path relative for MinGW's linker on Windows when Webots
    # is installed under a directory with Cyrillic characters.
    $build = New-Item -ItemType Directory -Force 'build-webots'
    Copy-Item -LiteralPath (Join-Path $library 'Controller.lib') -Destination $build.FullName -Force
    $argsGcc = @('-std=c++17', '-O2', '-Wall', '-Wextra', '-Wpedantic', '-DNOMINMAX', '-static',
        '-Icommon', '-Irobot', "-I$include", 'webots/controllers/maze_robot/maze_robot.cpp',
        'robot/control/auto/slam.cpp', 'robot/systems/rpi/drive/drive_controller.cpp',
        'build-webots/Controller.lib', '-lws2_32', '-o', $Output)
    & $gcc @argsGcc
    if ($LASTEXITCODE -ne 0) { throw "Webots controller build failed ($LASTEXITCODE)." }
} finally {
    Pop-Location
}
Write-Host "Built $Output"
