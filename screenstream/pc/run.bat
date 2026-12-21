@echo off
rem Streams the second monitor to the ESP32-S31 screen. Extra arguments are passed through, e.g. run.bat --monitor 1
cd /d "%~dp0"
python screen_stream.py %*
pause
