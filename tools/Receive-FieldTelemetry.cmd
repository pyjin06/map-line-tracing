@echo off
powershell.exe -NoLogo -NoProfile -ExecutionPolicy Bypass -File "%~dp0Receive-FieldTelemetry.ps1" %*
pause
