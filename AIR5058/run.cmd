@echo off
setlocal
set "PYTHON=python"
if exist "%~dp0..\.venv\Scripts\python.exe" set "PYTHON=%~dp0..\.venv\Scripts\python.exe"
if exist "%~dp0.venv\Scripts\python.exe" set "PYTHON=%~dp0.venv\Scripts\python.exe"
"%PYTHON%" -Bu "%~dp0tools\dual_ur5e_with_gripper_camera.py" --viewer %*
exit /b %errorlevel%
