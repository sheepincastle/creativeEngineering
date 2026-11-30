@echo off
chcp 65001 >nul
setlocal
set "ROOT=%~dp0"
set "SCRIPT=%ROOT%tools\serve_dashboard.py"
set "HTML_PATH=%ROOT%firmware\arm_receiver\data\index.html"

if exist "C:\.platformio\penv\Scripts\python.exe" (
    "C:\.platformio\penv\Scripts\python.exe" "%SCRIPT%"
    goto :end
)

if exist "%USERPROFILE%\.platformio\penv\Scripts\python.exe" (
    "%USERPROFILE%\.platformio\penv\Scripts\python.exe" "%SCRIPT%"
    goto :end
)

python -c "import sys" >nul 2>nul
if %errorlevel%==0 (
    python "%SCRIPT%"
    goto :end
)

echo Python을 찾지 못해 PowerShell 내장 웹서버로 대시보드를 실행합니다...
powershell -NoProfile -ExecutionPolicy Bypass -Command ^
  "$ErrorActionPreference='Stop';" ^
  "$html = [System.IO.File]::ReadAllBytes('%HTML_PATH%');" ^
  "$listener = New-Object System.Net.HttpListener;" ^
  "$listener.Prefixes.Add('http://localhost:8080/');" ^
  "$listener.Start();" ^
  "Write-Host '대시보드 서버 실행 중: http://localhost:8080 (종료: Ctrl+C)';" ^
  "Write-Host '브라우저 상단 [USB 유선 연결] 버튼을 눌러 아두이노 우노를 선택하세요.';" ^
  "Start-Process 'http://localhost:8080/';" ^
  "try { while ($listener.IsListening) { $ctx = $listener.GetContext(); $res = $ctx.Response; $res.Headers.Add('Cache-Control','no-store'); $res.ContentType = 'text/html; charset=utf-8'; $res.ContentLength64 = $html.Length; $res.OutputStream.Write($html, 0, $html.Length); $res.OutputStream.Close(); } } finally { $listener.Stop(); }"

:end
if %errorlevel% neq 0 pause
