@echo off
setlocal DisableDelayedExpansion
title ORCA Core - Control Desk
set "ORCA_PROJECT=%~dp0"
set "ORCA_PYTHON="
pushd "%ORCA_PROJECT%"
if errorlevel 1 exit /b 1

rem Prefer the configured Conda environment, matching start_orca.pyw.
if exist "orca_environment.local.json" (
    for /f "delims=" %%P in ('powershell.exe -NoLogo -NoProfile -Command "$ErrorActionPreference = 'Stop'; $config = ConvertFrom-Json -InputObject (Get-Content -Raw -LiteralPath (Join-Path $env:ORCA_PROJECT 'orca_environment.local.json')); if (-not $config.conda_prefix) { throw 'Missing conda_prefix' }; Join-Path $config.conda_prefix 'python.exe'"') do set "ORCA_PYTHON=%%P"
    goto validate
)
if defined CONDA_PREFIX if exist "%CONDA_PREFIX%\conda-meta" if not exist "%CONDA_PREFIX%\condabin" (
    set "ORCA_PYTHON=%CONDA_PREFIX%\python.exe"
    goto validate
)
set "ORCA_PYTHON=%ORCA_PROJECT%.conda\python.exe"

:validate
if not defined ORCA_PYTHON goto missing_environment
if not exist "%ORCA_PYTHON%" goto missing_environment
set "PYTHONUTF8=1"
echo Starting ORCA Core...
echo Close the window or press Ctrl+C here to exit.
"%ORCA_PYTHON%" -X utf8 "%ORCA_PROJECT%start_orca.pyw"
set "ORCA_EXIT=%ERRORLEVEL%"
if not "%ORCA_EXIT%"=="0" (
    echo ORCA exited with code %ORCA_EXIT%.
    pause
)
popd
exit /b %ORCA_EXIT%

:missing_environment
echo Project Conda environment not found.
echo Check conda_prefix in orca_environment.local.json or follow README.md.
pause
popd
exit /b 1
