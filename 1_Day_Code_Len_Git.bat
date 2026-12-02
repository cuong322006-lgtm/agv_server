@echo off
chcp 65001 >nul
cd /d "%~dp0"

set "PY_CMD="
if exist "venv\Scripts\python.exe" set "PY_CMD=venv\Scripts\python.exe"
if not defined PY_CMD (
    where py >nul 2>nul && set "PY_CMD=py"
)
if not defined PY_CMD (
    for /d %%D in ("%LOCALAPPDATA%\Programs\Python\Python*" "C:\Program Files\Python*" "C:\Python*") do (
        if exist "%%~D\python.exe" set "PY_CMD=%%~D\python.exe"
    )
)
if not defined PY_CMD (
    for /f "delims=" %%P in ('where python 2^>nul') do (
        echo "%%P" | findstr /i "WindowsApps" >nul || (if not defined PY_CMD set "PY_CMD=%%P")
    )
)

if not defined PY_CMD (
    echo [!] May tinh chua nhan dien duoc Python!
    echo [*] Hay cai lai Python va nho TICH VAO O "Add python.exe to PATH" o man hinh dau tien!
    echo     Hoac tat "App execution aliases" cho python.exe trong Windows Settings.
    pause
    exit /b 1
)

if exist "src\git_helper.py" (
    "%PY_CMD%" src\git_helper.py push
) else (
    "%PY_CMD%" git_helper.py push
)
echo.
pause
