@echo off
setlocal
set "ROOT=%~dp0"
set "SCRIPT=%ROOT%tools\serve_dashboard.py"
set "HTML_PATH=%ROOT%firmware\arm_receiver\data\index.html"
set "PYTHONUTF8=1"
set "PYTHONIOENCODING=utf-8"

if exist "C:\.platformio\penv\Scripts\python.exe" (
    "C:\.platformio\penv\Scripts\python.exe" "%SCRIPT%"
    goto :end
)

if exist "%USERPROFILE%\.platformio\penv\Scripts\python.exe" (
    "%USERPROFILE%\.platformio\penv\Scripts\python.exe" "%SCRIPT%"
    goto :end
)

where py >nul 2>nul
if not errorlevel 1 (
    py -3 -c "import sys" >nul 2>nul
    if not errorlevel 1 (
        py -3 "%SCRIPT%"
        goto :end
    )
)

where python >nul 2>nul
if not errorlevel 1 (
    python -c "import sys" >nul 2>nul
    if not errorlevel 1 (
        python "%SCRIPT%"
        goto :end
    )
)

echo Python not found. Starting built-in PowerShell dashboard server...
powershell -NoProfile -ExecutionPolicy Bypass -Command "$ErrorActionPreference='Stop'; [Console]::OutputEncoding=[System.Text.Encoding]::UTF8; $html=[System.IO.File]::ReadAllBytes($env:HTML_PATH); $listener=New-Object System.Net.HttpListener; $listener.Prefixes.Add('http://localhost:8080/'); $listener.Start(); Write-Host 'Dashboard server running: http://localhost:8080/ (Press Ctrl+C to stop)'; Start-Process 'http://localhost:8080/'; try { while ($listener.IsListening) { $ctx=$listener.GetContext(); $res=$ctx.Response; $res.Headers.Add('Cache-Control','no-store'); $res.ContentType='text/html; charset=utf-8'; $res.ContentLength64=$html.Length; $res.OutputStream.Write($html,0,$html.Length); $res.OutputStream.Close() } } finally { $listener.Stop() }"

:end
if errorlevel 1 pause
