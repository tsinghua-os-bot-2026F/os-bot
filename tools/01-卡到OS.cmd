@echo off
setlocal
chcp 65001 >nul
"%ProgramFiles%\PowerShell\7\pwsh.exe" -NoLogo -NoProfile -File "%~dp0..\card-tools\Sync.ps1" -Direction Pull
set "result=%errorlevel%"
pause
exit /b %result%
