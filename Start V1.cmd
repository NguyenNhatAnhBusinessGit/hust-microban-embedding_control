@echo off
setlocal EnableExtensions DisableDelayedExpansion
title Microban V1 - Setup and viewer
pushd "%~dp0" || exit /b 1
set "PYTHONHOME="
set "PYTHONPATH="
if exist ".venv\Scripts\python.exe" goto run
if exist ".venv" (
    echo This .venv is incomplete or from another system. Rename it and try again.
    goto failed
)
echo Creating a local Python 3.13 environment...
py -3.13 -c "import sys; assert sys.maxsize > 2**32" >nul 2>&1
if errorlevel 1 goto bootstrap
py -3.13 -m venv .venv || goto failed
goto run

:bootstrap
echo Getting the verified uv helper to locate or download Python 3.13...
if not exist ".local" (
    mkdir ".local" || goto failed
)
set "UV_WHEEL=.local\uv-0.14.0-win.whl"
curl.exe --fail --show-error --location --retry 2 --proto "=https" -o "%UV_WHEEL%" "https://files.pythonhosted.org/packages/bf/58/06a44d31faa6c149eb8ff52b5f8788a1a7ab49a99600d648c49c96d0f53d/uv-0.14.0-py3-none-win_amd64.whl" || goto failed
powershell.exe -NoProfile -NonInteractive -Command "$ErrorActionPreference='Stop'; $bytes=[IO.File]::ReadAllBytes($env:UV_WHEEL); $hash=[Security.Cryptography.SHA256]::Create().ComputeHash($bytes); if ([BitConverter]::ToString($hash).Replace('-','') -ne 'bf2aa77b0798ddc74520593c4a89f37deca603761eec08a792587a934f42ecb3') {throw 'Unexpected uv checksum'}" || goto failed
tar.exe -xf "%UV_WHEEL%" -C .local --strip-components=2 uv-0.14.0.data/scripts/uv.exe || goto failed
set "UV_PYTHON_INSTALL_DIR=%CD%\.local\python"
".local\uv.exe" venv --no-config --python 3.13 --seed .venv || goto failed

:run
".venv\Scripts\python.exe" tools\desktop.py %*
if errorlevel 1 goto failed
popd
exit /b 0

:failed
echo.
echo Start failed. Check the message above and the desktop setup in README.md.
if "%~1"=="" pause
popd
exit /b 1
