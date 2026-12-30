@echo off
setlocal
rem Configure these three installation paths on your machine before running.
set "PRESCAN_ROOT=D:\PreScan8.50\PreScan_8.5.0"
set "MATLABHOME=C:\Program Files\MATLAB\R2025a"
set "MW_MINGW64_LOC=C:\toolchains\mingw64"
set "EXPREPOS=%~dp0experiments"
set "TASK1_LIVE=%EXPREPOS%\Task1_Live3D\Task1_CoopLaneChange"
set "TASK1_TOOLS=%~dp0tools"
if not exist "%MATLABHOME%\bin\matlab.exe" exit /b 1
if not exist "%PRESCAN_ROOT%\bin\ViewerProxyFederate.exe" exit /b 1
if not exist "%MW_MINGW64_LOC%\bin\gcc.exe" exit /b 1
if not exist "%TASK1_LIVE%\Task1_CoopLaneChange_cs.slx" exit /b 1
set "PRESCAN=%PRESCAN_ROOT%"
set "PRESCANDATA=%PRESCAN_ROOT%"
set "PRESCANBUILD=%PRESCAN_ROOT%"
set "PRESCANCOREBUILD=%PRESCAN_ROOT%"
set "_CLUSTER_NETWORK_NAME_=localhost"
set "COMPUTERNAME=localhost"
set "PATH=%PRESCAN_ROOT%\bin;%MW_MINGW64_LOC%\bin;%MATLABHOME%\bin;%PATH%"
start "Task 1 Live3D" "%MATLABHOME%\bin\matlab.exe" -desktop -nosplash -r "cd(getenv('PRESCAN_ROOT')); prescan_startup; cd(getenv('TASK1_LIVE')); addpath(getenv('TASK1_TOOLS')); open_system('Task1_CoopLaneChange_cs.slx');"
exit /b
