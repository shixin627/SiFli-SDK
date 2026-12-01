@echo off
setlocal
chcp 65001 >nul
set "PYTHONUTF8=1"
cd /d "%~dp0"

rem Prefer the existing Python 3 launcher, then the watch build environment.
set "GUI_PYTHON="
call :probe py.exe -3
if defined GUI_PYTHON goto run
if defined ENV_ROOT call :probe "%ENV_ROOT%\tools\python-3.11.9-amd64\python.exe"
if defined GUI_PYTHON goto run
for %%D in (C:\dev\env_latest C:\dev\env) do if not defined GUI_PYTHON call :probe "%%D\tools\python-3.11.9-amd64\python.exe"
if defined GUI_PYTHON goto run
call :probe "%LOCALAPPDATA%\Programs\Python\Python312\python.exe"
if defined GUI_PYTHON goto run
for /f "delims=" %%P in ('where python.exe 2^>nul ^| findstr /i /v /l /c:"\Microsoft\WindowsApps\"') do if not defined GUI_PYTHON call :probe "%%P"
if defined GUI_PYTHON goto run
echo Could not find Python 3 with working Tk. Check ENV_ROOT or install Python with Tcl/Tk.
pause
exit /b 1

:probe
"%~1" %2 -c "import sys, tkinter; assert sys.version_info.major == 3; root=tkinter.Tk(); root.withdraw(); root.destroy()" >nul 2>&1
if errorlevel 1 exit /b 0
set "GUI_PYTHON=%~1"
set "GUI_PY_SWITCH=%2"
exit /b 0

:run
"%GUI_PYTHON%" %GUI_PY_SWITCH% "%~dp0release_gui.py" %*
set "GUI_RC=%errorlevel%"
if "%GUI_RC%"=="0" exit /b 0
echo Release GUI failed. See the Python error above.
pause
exit /b %GUI_RC%
