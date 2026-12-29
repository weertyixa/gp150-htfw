@echo off
setlocal
cd /d "%~dp0"
if "%~1"=="" (
    python studio\server.py
) else (
    python studio\server.py "%~1"
)
if errorlevel 1 pause
