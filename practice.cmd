@echo off
setlocal
cd /d "%~dp0"
".venv\Scripts\python.exe" practice.py
set "result=%errorlevel%"
pause
exit /b %result%
