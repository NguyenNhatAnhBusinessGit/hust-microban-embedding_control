@echo off
setlocal
cd /d "%~dp0..\.." || exit /b 1
".venv\Scripts\python.exe" -m Workspace.Examples.practice
set "result=%errorlevel%"
pause
exit /b %result%
