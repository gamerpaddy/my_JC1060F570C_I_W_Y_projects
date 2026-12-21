@echo off
rem Settings window + tray icon (no console window). Pass --minimized to start hidden in the tray.
cd /d "%~dp0"
start "" pythonw screen_stream_gui.py %*
