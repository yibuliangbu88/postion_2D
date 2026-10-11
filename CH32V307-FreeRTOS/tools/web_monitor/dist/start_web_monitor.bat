@echo off
setlocal
cd /d "%~dp0"
start "CH32V307 Web Monitor Server" /min py -3 -m http.server 8000 --directory "%~dp0"
timeout /t 1 /nobreak >nul
start "" "http://localhost:8000/odometry_monitor.html"
echo Web monitor is running at http://localhost:8000/odometry_monitor.html
echo Close the server window to stop it.
