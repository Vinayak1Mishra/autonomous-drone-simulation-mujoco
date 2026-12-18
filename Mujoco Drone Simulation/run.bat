@echo off
title Neon Grid Space Simulation - MuJoCo
echo ==========================================================
echo Starting Neon Grid Space Simulation - Environment Creation
echo ==========================================================
echo.

cd /d "%~dp0"

:: Use Python from PATH, or the original install location if it is there
set PYTHON_EXE=python
if exist "C:\Users\Dell\AppData\Local\Programs\Python\Python312\python.exe" set PYTHON_EXE=C:\Users\Dell\AppData\Local\Programs\Python\Python312\python.exe
"%PYTHON_EXE%" --version
if errorlevel 1 (
    echo [ERROR] Python was not found. Install Python 3.10 or newer from python.org
    echo         and tick "Add python.exe to PATH" during setup.
    pause
    exit /b 1
)
echo.

:: Install everything the simulation needs
echo [INFO] Checking dependencies...
"%PYTHON_EXE%" -m pip install --quiet -r requirements.txt
if errorlevel 1 (
    echo [ERROR] Could not install the dependencies. Check your internet connection.
    pause
    exit /b 1
)
echo [INFO] Dependencies checked.
echo.

:: Generate visual assets
echo [INFO] Running asset generator (generate_assets.py)...
"%PYTHON_EXE%" generate_assets.py
if %ERRORLEVEL% neq 0 (
    echo [ERROR] Visual asset generation failed.
    pause
    exit /b %ERRORLEVEL%
)
echo.

echo [INFO] Populating dynamic stone formations (add_rocks.py)...
"%PYTHON_EXE%" add_rocks.py
if %ERRORLEVEL% neq 0 (
    echo [WARNING] Dynamic stone generation failed, using existing scene.xml structure.
)
echo.

:: Run simulation
echo [INFO] Launching MuJoCo Simulator (simulate.py)...
"%PYTHON_EXE%" simulate.py
if %ERRORLEVEL% neq 0 (
    echo [ERROR] Simulator exited with an error.
)

echo.
echo ==========================================================
echo Simulation ended. Press any key to close this window.
echo ==========================================================
pause
