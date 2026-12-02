@echo off
cd /d "%~dp0"
echo =================================================================
echo   HUAN LUYEN AI TU LAI AGV (IMITATION LEARNING - BEHAVIORAL CLONING)
echo =================================================================
echo.
if exist "venv\Scripts\activate.bat" (
    call venv\Scripts\activate.bat
) else if exist "..\venv\Scripts\activate.bat" (
    call ..\venv\Scripts\activate.bat
) else (
    echo [!] Chua tim thay moi truong ao venv. Hay chay tools\install.bat truoc!
    pause
    exit /b 1
)

if exist "..\src\train_nav_ai.py" (
    python ..\src\train_nav_ai.py %*
) else (
    python src\train_nav_ai.py %*
)
pause
