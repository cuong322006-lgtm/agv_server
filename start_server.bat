@echo off
cd /d "%~dp0"
echo =================================================================
echo       KHOI DONG AGV SERVER DASHBOARD (PORT 8000)
echo =================================================================
echo.
if exist "tools\venv\Scripts\python.exe" (
    echo [*] Da tim thay moi truong ao tai tools\venv.
    call tools\venv\Scripts\activate.bat
) else if exist "venv\Scripts\python.exe" (
    echo [*] Da tim thay moi truong ao tai venv.
    call venv\Scripts\activate.bat
) else (
    echo [!] Chua tim thay moi truong ao venv. Dang tu dong chay cai dat...
    if exist "tools\install.bat" (
        call tools\install.bat
    ) else (
        call install.bat
    )
    cd /d "%~dp0"
    if exist "tools\venv\Scripts\activate.bat" (
        call tools\venv\Scripts\activate.bat
    ) else if exist "venv\Scripts\activate.bat" (
        call venv\Scripts\activate.bat
    )
)
echo [*] Dang khoi dong FastAPI Server...
if exist "src\main.py" (
    python src\main.py
) else (
    python main.py
)
pause
