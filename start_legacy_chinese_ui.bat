@echo off
setlocal DisableDelayedExpansion
title ORCA - Original Joint Debug UI
set "LEGACY_ORCA_DIR=%USERPROFILE%\Desktop\robo test"
set "LEGACY_ORCA_PYTHON=C:\anaconda\envs\robot_project\python.exe"
if not exist "%LEGACY_ORCA_PYTHON%" goto missing
if not exist "%LEGACY_ORCA_DIR%\test.py" goto missing
if not exist "%LEGACY_ORCA_DIR%\joint_motion.py" goto missing
echo Close the current ORCA Control Desk before using this program.
echo Running the original test.py unchanged.
echo Select one joint and tap an arrow key for the first comparison.
pushd "%LEGACY_ORCA_DIR%"
if errorlevel 1 exit /b 1
"%LEGACY_ORCA_PYTHON%" -X utf8 "%LEGACY_ORCA_DIR%\test.py"
set "LEGACY_ORCA_EXIT=%ERRORLEVEL%"
popd
if not "%LEGACY_ORCA_EXIT%"=="0" pause
exit /b %LEGACY_ORCA_EXIT%

:missing
echo Could not find the original UI or the robot_project Conda Python.
echo Expected UI: %LEGACY_ORCA_DIR%\test.py
echo Expected Python: %LEGACY_ORCA_PYTHON%
pause
exit /b 1
