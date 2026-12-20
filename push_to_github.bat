@echo off
setlocal EnableDelayedExpansion
cd /d "%~dp0"

set "REMOTE_URL=https://github.com/CUHK-Robocon/make-mechan-greater-again.git"
set "APP_VER=0.0.0"
if exist "%~dp0VERSION" (
    for /f "usebackq tokens=*" %%V in ("%~dp0VERSION") do (
        set "APP_VER=%%V"
    )
)
set "APP_VER=!APP_VER: =!"
set "TAG_NAME=v!APP_VER!"

echo ============================================================
echo   MechKit v!APP_VER! - GitHub Publisher
echo   CAD Automation ^& Fabrication Suite
echo   Target: %REMOTE_URL%
echo ============================================================
echo.

where git >nul 2>&1
if errorlevel 1 (
    if exist "C:\Program Files\Git\cmd\git.exe" (
        set "PATH=C:\Program Files\Git\cmd;%PATH%"
    ) else if exist "C:\msys64\usr\bin\git.exe" (
        set "PATH=C:\msys64\usr\bin;%PATH%"
    )
)

where git >nul 2>&1
if errorlevel 1 (
    echo [ERROR] Git is not installed or not in PATH.
    echo Please install Git for Windows from https://git-scm.com/download/win
    echo or install git in MSYS2: pacman -S git
    pause
    exit /b 1
)

if not exist ".git" (
    echo [1/6] Initializing local Git repository ^(branch: main^)...
    git init -b main
    if errorlevel 1 (
        git init
        git checkout -b main
    )
) else (
    echo [1/6] Existing Git repository found.
    git branch -M main
)

git config --get user.name >nul 2>&1
if errorlevel 1 (
    set /p GIT_NAME="Enter your Git user.name (e.g. Europaaaaaa): "
    git config user.name "!GIT_NAME!"
)

git config --get user.email >nul 2>&1
if errorlevel 1 (
    set /p GIT_EMAIL="Enter your Git user.email: "
    git config user.email "!GIT_EMAIL!"
)

echo.
echo [2/6] Configuring remote origin...
git config credential.useHttpPath true
git config --unset credential.https://github.com.username >nul 2>&1
git remote get-url origin >nul 2>&1
if errorlevel 1 (
    git remote add origin "%REMOTE_URL%"
) else (
    git remote set-url origin "%REMOTE_URL%"
)

echo.
echo [3/6] Staging source files ^(respecting .gitignore, incl. renames/deletions^)...
git add -A
git status -s

echo.
echo [4/6] Committing changes...
git diff --cached --quiet
if errorlevel 1 (
    set "DEFAULT_MSG=Publish MechKit !TAG_NAME!"
    set /p COMMIT_MSG="Commit message (Enter for '!DEFAULT_MSG!', Ctrl+C to cancel): "
    if "!COMMIT_MSG!"=="" set "COMMIT_MSG=!DEFAULT_MSG!"
    git commit -m "!COMMIT_MSG!"
    if errorlevel 1 (
        echo [ERROR] git commit failed.
        pause
        exit /b 1
    )
) else (
    echo No new staged changes to commit. Checking push state...
)

echo.
echo [5/6] Release tag check ^(!TAG_NAME!^)...
git rev-parse -q --verify "refs/tags/!TAG_NAME!" >nul 2>&1
if errorlevel 1 (
    set "DO_TAG=N"
    set /p DO_TAG="Create git tag !TAG_NAME! on HEAD? [y/N]: "
    if /i "!DO_TAG!"=="y" (
        git tag -a "!TAG_NAME!" -m "MechKit !TAG_NAME! - CAD Automation & Fabrication Suite"
        if errorlevel 1 (
            echo [WARN] Failed to create tag !TAG_NAME!. Continuing with push...
        ) else (
            echo Created tag !TAG_NAME!.
        )
    ) else (
        echo Skipping tag creation.
    )
) else (
    echo Tag !TAG_NAME! already exists.
)

echo.
echo [6/6] Pushing to GitHub ^(origin main^)...
echo ^(If a browser or credential dialog opens, sign in with your GitHub account.^)
git push -u origin main
if errorlevel 1 (
    echo.
    echo [TIP] If the remote repository has new commits, run:
    echo       git pull --rebase origin main
    echo       and then re-run push_to_github.bat.
    pause
    exit /b 1
)
git push origin --tags
if errorlevel 1 (
    echo [WARN] Main branch pushed, but pushing tags returned an error.
)

echo.
echo ============================================================
echo   Push completed successfully!
echo   Repo: https://github.com/CUHK-Robocon/make-mechan-greater-again
if exist "dist\MechKit-!APP_VER!-win64-setup.exe" (
    echo.
    echo   Release artifacts ready in dist\:
    echo     - dist\MechKit-!APP_VER!-win64-setup.exe
    if exist "dist\MechKit-!APP_VER!-win64-portable.zip" echo     - dist\MechKit-!APP_VER!-win64-portable.zip
    if exist "dist\latest.json" echo     - dist\latest.json
)
echo ============================================================
echo.
pause
