@echo off
setlocal
set "CONTROL_DIR=%~dp0build-control"
if not exist "%CONTROL_DIR%\control.exe" set "CONTROL_DIR=%~dp0build-windows"
if not exist "%CONTROL_DIR%\control.exe" (
    echo Control is not built. Run build_windows.ps1 -ControlOnly first.
    pause
    exit /b 1
)

set "MSYS_BIN=C:\msys64\ucrt64\bin"
if not exist "%MSYS_BIN%\gst-inspect-1.0.exe" set "MSYS_BIN=%~dp0build-toolchain\msys64\ucrt64\bin"
set "PATH=%MSYS_BIN%;%PATH%"
start "Robot Control" /D "%CONTROL_DIR%" "%CONTROL_DIR%\control.exe"
