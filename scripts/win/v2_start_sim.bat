@echo off
REM Atalho: Isaac Sim + Pegasus (Windows). Argumentos: [--headless] [--timeout SEG]
powershell.exe -NoProfile -ExecutionPolicy Bypass -File "%~dp0v2_start_sim.ps1" %*
