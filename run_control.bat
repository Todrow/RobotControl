@echo off
set "PATH=C:\msys64\ucrt64\bin;%PATH%"
start "Robot Control" "%~dp0build-windows\control.exe"
