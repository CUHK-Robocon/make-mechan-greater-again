@echo off
setlocal
powershell -NoProfile -ExecutionPolicy Bypass -File "%~dp0packaging\build_installer.ps1"
if errorlevel 1 (
    echo.
    echo Packaging failed! See error messages above.
    pause
    exit /b 1
)
echo.
echo Press any key to open the dist\ folder...
pause >nul
explorer "%~dp0dist"
