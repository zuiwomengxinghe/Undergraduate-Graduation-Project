@echo off
setlocal
set "PYTHONUTF8=1"
python -B "%~dp0server.py" --port 0 --open
if errorlevel 1 pause
