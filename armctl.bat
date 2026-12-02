@echo off
REM armctl: drive the capstan arm without Claude. Usage: armctl   or   armctl home "test 1-10" park
cd /d "%~dp0"
".venv\Scripts\python.exe" -m armctl.cli %*
