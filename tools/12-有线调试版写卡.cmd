@echo off
setlocal
chcp 65001 >nul
set "check="
if /i "%~1"=="-CheckOnly" set "check=-CheckOnly"
"%ProgramFiles%\PowerShell\7\pwsh.exe" -NoLogo -NoProfile -File "%~dp0..\card-tools\Sync.ps1" -Direction Wired %check%
set "result=%errorlevel%"
if not defined check pause
exit /b %result%
