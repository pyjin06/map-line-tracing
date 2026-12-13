@echo off
setlocal
cd /d "%~dp0.."
python -c "import sys, tkinter; assert sys.version_info >= (3, 10)" >nul 2>&1
if not errorlevel 1 goto use_python
py -3 -c "import sys, tkinter; assert sys.version_info >= (3, 10)" >nul 2>&1
if not errorlevel 1 goto use_launcher
echo Python 3.10+ with Tk is required for Field43.
pause
exit /b 1

:use_python
python -X utf8 -m field43 gui %*
goto finished

:use_launcher
py -3 -X utf8 -m field43 gui %*

:finished
set "field43_result=%errorlevel%"
if not "%field43_result%"=="0" pause
exit /b %field43_result%
