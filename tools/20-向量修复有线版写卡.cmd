@echo off
setlocal
chcp 65001 >nul
if not "%~2"=="" exit /b 2
if /i "%~1"=="-CheckOnly" goto check
if not "%~1"=="" exit /b 2
pwsh.exe -NoLogo -NoProfile -File "%~dp0..\card-tools\Sync.ps1" -Direction Wired -Feedback -SelectMode
set "rc=%errorlevel%"
pause
exit /b %rc%
:check
pwsh.exe -NoLogo -NoProfile -File "%~dp0..\card-tools\Sync.ps1" -Direction Wired -Feedback -CheckOnly
if errorlevel 1 exit /b 1
pwsh.exe -NoLogo -NoProfile -File "%~dp0..\card-tools\Sync.ps1" -Direction Wired -Feedback -RebuildRoot -CheckOnly
exit /b %errorlevel%
