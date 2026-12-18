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
echo [*] Dang kiem tra va giai phong cong 8000/8888/8889 (neu co ban Server cu)...
for /f "tokens=5" %%a in ('netstat -aon ^| findstr ":8000 " ^| findstr "LISTENING"') do taskkill /F /PID %%a >nul 2>&1
for /f "tokens=5" %%a in ('netstat -aon ^| findstr ":8888 " ^| findstr "LISTENING"') do taskkill /F /PID %%a >nul 2>&1
for /f "tokens=5" %%a in ('netstat -aon ^| findstr ":8889 "') do taskkill /F /PID %%a >nul 2>&1
netsh advfirewall firewall add rule name="AGV_Server_Direct_LAN_TCP" dir=in action=allow protocol=TCP localport=8000,8888 >nul 2>&1
netsh advfirewall firewall add rule name="AGV_Server_Direct_LAN_UDP" dir=in action=allow protocol=UDP localport=8889 >nul 2>&1
echo [*] Dang khoi dong FastAPI Server (Ho tro truyen thang UDP/LAN Sieu Toc ^<2ms)...
if exist "src\main.py" (
    python src\main.py
) else (
    python main.py
)
pause
