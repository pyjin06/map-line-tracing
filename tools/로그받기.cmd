@echo off
powershell.exe -NoProfile -ExecutionPolicy Bypass -File "%~dp0Save-RunTrace.ps1" -Auto
if errorlevel 1 pause
