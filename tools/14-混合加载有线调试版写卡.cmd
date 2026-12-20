@echo off
setlocal
chcp 65001 >nul
set "check="
if not "%~2"=="" exit /b 2
if /i "%~1"=="-CheckOnly" set "check=-CheckOnly"
if not "%~1"=="" if not defined check exit /b 2
"%ProgramFiles%\PowerShell\7\pwsh.exe" -NoLogo -NoProfile -File "%~dp0..\card-tools\Sync.ps1" -Direction Wired -Hybrid %check%
set "result=%errorlevel%"
if not defined check pause
exit /b %result%
