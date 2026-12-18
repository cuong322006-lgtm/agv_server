@echo off
:: Tu dong xin quyen Administrator de mo cong Firewall LAN Sieu Toc (TCP 8000, 8888 va UDP 8889)
net session >nul 2>&1
if %errorLevel% neq 0 (
    echo [*] Dang yeu cau quyen Administrator de mo cong Windows Firewall cho ESP32 truyen thang LAN...
    powershell -Command "Start-Process '%~f0' -Verb RunAs"
    exit /b
)

echo =================================================================
echo   MO CONG TRUYEN THANG LAN / UDP SIEU TOC (^< 2ms) CHO 2 ESP32
echo =================================================================
netsh advfirewall firewall delete rule name="AGV_Server_Direct_LAN_TCP" >nul 2>&1
netsh advfirewall firewall delete rule name="AGV_Server_Direct_LAN_UDP" >nul 2>&1
netsh advfirewall firewall add rule name="AGV_Server_Direct_LAN_TCP" dir=in action=allow protocol=TCP localport=8000,8888 profile=any
netsh advfirewall firewall add rule name="AGV_Server_Direct_LAN_UDP" dir=in action=allow protocol=UDP localport=8889 profile=any
echo.
echo [OK] Da mo thanh cong cong TCP 8000/8888 va UDP 8889 tren moi mang Wi-Fi / Hotspot!
pause
