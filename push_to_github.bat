@echo off
setlocal EnableDelayedExpansion
cd /d "%~dp0"

set "REMOTE_URL=https://github.com/CUHK-Robocon/make-mechan-greater-again.git"

echo ============================================================
echo   Tunpo GitHub Publisher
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
    echo [1/5] Initializing local Git repository ^(branch: main^)...
    git init -b main
    if errorlevel 1 (
        git init
        git checkout -b main
    )
) else (
    echo [1/5] Existing Git repository found.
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
echo [2/5] Configuring remote origin ^(CUHK-Robocon^)...
git config credential.useHttpPath true
git config --unset credential.https://github.com.username >nul 2>&1
git remote get-url origin >nul 2>&1
if errorlevel 1 (
    git remote add origin "%REMOTE_URL%"
) else (
    git remote set-url origin "%REMOTE_URL%"
)

echo.
echo [3/5] Staging source files ^(respecting .gitignore^)...
git add .
git status -s

echo.
echo [4/5] Committing changes...
git diff --cached --quiet
if errorlevel 1 (
    set /p COMMIT_MSG="Commit message (press Enter for 'Publish Tunpo v0.0.3'): "
    if "!COMMIT_MSG!"=="" set "COMMIT_MSG=Publish Tunpo v0.0.3"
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
echo [5/5] Pushing to GitHub (origin main)...
echo (If a browser or credential dialog opens, sign in with your GitHub account.)
git push -u origin main
if errorlevel 1 (
    echo.
    echo [TIP] If the remote repository already had an initial commit ^(README/LICENSE^),
    echo       run: git pull --rebase origin main  and then re-run this script.
    pause
    exit /b 1
)
git push origin --tags

echo.
echo ============================================================
echo   Push completed successfully!
echo   Repo: https://github.com/CUHK-Robocon/make-mechan-greater-again
echo ============================================================
echo.
pause
