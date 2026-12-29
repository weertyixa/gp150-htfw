@echo off
setlocal
cd /d "%~dp0"
python emu\gp150_host.py %*
if errorlevel 1 pause
