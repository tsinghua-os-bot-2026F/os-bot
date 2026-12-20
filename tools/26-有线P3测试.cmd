@echo off
setlocal
chcp 65001 >nul
if /i "%~1"=="-CheckOnly" goto check
if not "%~1"=="" exit /b 2
pwsh.exe -NoLogo -NoProfile -File "%~dp0..\card-tools\Sync.ps1" -Direction Wired -Feedback -P3Profile
set "rc=%errorlevel%"
pause
exit /b %rc%
:check
pwsh.exe -NoLogo -NoProfile -File "%~dp0..\card-tools\Sync.ps1" -Direction Wired -Feedback -P3Profile -CheckOnly
exit /b %errorlevel%
