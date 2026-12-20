@echo off
setlocal
chcp 65001 >nul
if not "%~2"=="" exit /b 2
if /i "%~1"=="-CheckOnly" goto check
if not "%~1"=="" exit /b 2
pwsh.exe -NoLogo -NoProfile -File "%~dp0..\card-tools\Sync.ps1" -Direction Wired -Feedback -P2Profile
set "rc=%errorlevel%"
pause
exit /b %rc%
:check
pwsh.exe -NoLogo -NoProfile -File "%~dp0..\card-tools\Sync.ps1" -Direction Wired -Feedback -P2Profile -CheckOnly
exit /b %errorlevel%
