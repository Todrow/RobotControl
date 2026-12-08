@echo off
set "PATH=C:\msys64\ucrt64\bin;%PATH%"
"%~dp0build-windows\robot.exe" --lidar-source sim --simulate-light --video-source none --log-dir "%~dp0simulation-logs"
