param([ValidatePattern('^[R-Z]$')][string]$Drive = 'R', [switch]$Imu)
$ErrorActionPreference = 'Stop'
$mapped = $false
try {
    if (Test-Path "${Drive}:/") { throw "Drive ${Drive}: is in use; choose another -Drive." }
    & subst "${Drive}:" $PSScriptRoot
    if ($LASTEXITCODE -ne 0) { throw 'Cannot create the temporary ASCII path' }
    $mapped = $true
    $env:PLATFORMIO_CORE_DIR = "${Drive}:/.pio-core"
    $pythonExe = Join-Path $PSScriptRoot '.venv-pio/Scripts/python.exe'
    if (-not (Test-Path -LiteralPath $pythonExe)) { throw 'Install PlatformIO with Python 3.11+ into .venv-pio first; see README.' }
    $motorEnv = if ($Imu) { 'esp32-c3-mpu' } else { 'esp32-c3' }
    $transmitterEnv = if ($Imu) { 'esp32-c3-transmitter-mpu' } else { 'esp32-c3-transmitter' }
    & $pythonExe -m platformio run --project-dir "${Drive}:/robot/systems/esp32" -e $motorEnv
    if ($LASTEXITCODE -ne 0) { throw 'ESP32-C3 firmware build failed' }
    & $pythonExe -m platformio run --project-dir "${Drive}:/" -e $transmitterEnv
    if ($LASTEXITCODE -ne 0) { throw 'transmitter.ino build failed' }
} finally {
    if ($mapped) { & subst "${Drive}:" /D }
}
Write-Host "Built firmware under robot/systems/esp32/.pio/build/$motorEnv and its transmitter entry (not uploaded)."
