@echo off
chcp 65001 >nul
cd /d "%~dp0"
"C:\msys64\ucrt64\bin\python.exe" tuner.py
if errorlevel 1 pause
