@echo off
rem One command for everything (see arm_start.ps1):   arm   /   arm upload   /   arm off
powershell -NoProfile -ExecutionPolicy Bypass -File "%~dp0arm_start.ps1" %*
