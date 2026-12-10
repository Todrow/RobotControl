@echo off
rem Laptop-only check of marker highlighting: streams tests\marks_test.png
rem (yellow on white, yellow on black, white tape) to the control app as if it were the robot camera.
rem Then run run_control.bat, IP 127.0.0.1, Connect. Close this window to stop.
cd /d "%~dp0"
set "PATH=C:\msys64\ucrt64\bin;%PATH%"
title Test video for Marks - close to stop
gst-launch-1.0 multifilesrc location=tests/marks_test.png loop=true caps=image/png,framerate=10/1 ! pngdec ! videoconvert ! video/x-raw,format=I420 ! x264enc tune=zerolatency key-int-max=10 ! rtph264pay pt=96 config-interval=1 ! udpsink host=127.0.0.1 port=5003
pause
