$ErrorActionPreference = "Stop"
$dir = Split-Path -Parent $MyInvocation.MyCommand.Path
$server = Start-Process py -ArgumentList "-3", "-m", "http.server", "8000", "--directory", $dir -WindowStyle Hidden -PassThru
Start-Sleep -Seconds 1
Start-Process "http://localhost:8000/odometry_monitor.html"
Write-Host "Web monitor is running at http://localhost:8000/odometry_monitor.html"
Write-Host "Press Ctrl+C to stop this script."
try { Wait-Process -Id $server.Id } finally { Stop-Process -Id $server.Id -Force -ErrorAction SilentlyContinue }
