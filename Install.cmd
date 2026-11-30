@echo off
powershell.exe -NoProfile -ExecutionPolicy RemoteSigned -File "%~dp0Install.ps1" %*
set "SetupExit=%errorlevel%"
if not "%SetupExit%"=="0" echo Setup did not finish. See the message above.
if "%~1"=="" pause
exit /b %SetupExit%
