@echo off
setlocal
set /p CUR_VER=<"%~dp0VERSION"
echo ============================================================
echo   MechKit Release & Version Updater (Current: %CUR_VER%)
echo ============================================================
echo.
echo Choose an update action:
echo   [1] Bump PATCH version (e.g. 0.0.3 -^> 0.0.4) and build installer
echo   [2] Bump MINOR version (e.g. 0.0.3 -^> 0.1.0) and build installer
echo   [3] Enter a custom X.Y.Z version and build installer
echo   [Enter] Rebuild current version (%CUR_VER%) without bumping
echo.
set "CHOICE="
set /p CHOICE="Selection [1/2/3/Enter]: "

if "%CHOICE%"=="1" (
    powershell -NoProfile -ExecutionPolicy Bypass -File "%~dp0packaging\build_installer.ps1" -Bump patch
) else if "%CHOICE%"=="2" (
    powershell -NoProfile -ExecutionPolicy Bypass -File "%~dp0packaging\build_installer.ps1" -Bump minor
) else if "%CHOICE%"=="3" (
    set /p NEWVER="Enter new version (X.Y.Z): "
    powershell -NoProfile -ExecutionPolicy Bypass -File "%~dp0packaging\build_installer.ps1" -Version "%NEWVER%"
) else (
    powershell -NoProfile -ExecutionPolicy Bypass -File "%~dp0packaging\build_installer.ps1"
)

if errorlevel 1 (
    echo.
    echo Update/Packaging failed! See error messages above.
    pause
    exit /b 1
)
echo.
echo Press any key to open dist\ folder...
pause >nul
explorer "%~dp0dist"
