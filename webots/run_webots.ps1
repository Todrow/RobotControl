param([string]$WebotsRoot = $env:WEBOTS_HOME, [switch]$Rebuild)

$ErrorActionPreference = 'Stop'
if (-not $WebotsRoot) {
    $WebotsRoot = Get-ItemProperty 'HKLM:/SOFTWARE/Microsoft/Windows/CurrentVersion/Uninstall/*',
        'HKCU:/SOFTWARE/Microsoft/Windows/CurrentVersion/Uninstall/*' -ErrorAction SilentlyContinue |
        Where-Object { $_.DisplayName -like 'Webots*' -and $_.InstallLocation } |
        Select-Object -First 1 -ExpandProperty InstallLocation
}
if (-not $WebotsRoot) { throw 'Pass -WebotsRoot with your Webots installation directory.' }

$app = Join-Path $WebotsRoot 'msys64/mingw64/bin/webotsw.exe'
$exe = Join-Path $PSScriptRoot 'controllers/maze_robot/maze_robot.exe'
if ($Rebuild -or -not (Test-Path -LiteralPath $exe)) {
    & (Join-Path $PSScriptRoot 'build_webots.ps1') -WebotsRoot $WebotsRoot
}
$env:WEBOTS_HOME = $WebotsRoot
$env:PATH = (Join-Path $WebotsRoot 'msys64/mingw64/bin') + ';' +
    (Join-Path $WebotsRoot 'lib/controller') + ';' + $env:PATH
$world = Join-Path $PSScriptRoot 'worlds/robot_maze.wbt'
$layout = Join-Path $PSScriptRoot 'worlds/.robot_maze.wbproj'
if (Test-Path -LiteralPath $layout) {
    $settings = @(Get-Content -LiteralPath $layout |
        Where-Object { $_ -notlike 'renderingDevicePerspectives: RobotControl:*' })
} else {
    $settings = @('Webots Project File version R2025a')
}
$settings += 'renderingDevicePerspectives: RobotControl:Robot dashboard;1;1;0.69;0.12'
$settings += 'renderingDevicePerspectives: RobotControl:camera;0;1;0;0'
[IO.File]::WriteAllLines($layout, [string[]]$settings)
$launch = @{
    FilePath = $app
    WorkingDirectory = $WebotsRoot
    WindowStyle = 'Maximized'
    ArgumentList = @('--batch', '--mode=realtime', ('"' + $world + '"'))
}
Start-Process @launch
