@echo off
setlocal
set "PATH=C:\msys64\ucrt64\bin;%PATH%"
"%~dp0build\MechKit.exe" %*
