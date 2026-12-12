@echo off
setlocal
cd /d "%~dp0"
if exist "%~dp0runtime\uv.exe" set "PATH=%~dp0runtime;%PATH%"
where uv >nul 2>nul
if errorlevel 1 (
  echo Install uv first: https://docs.astral.sh/uv/getting-started/installation/
  pause
  exit /b 1
)
set "UV_PROJECT_ENVIRONMENT=.venv-Windows"
uv run --locked --python 3.12 python -B tools/preflight.py %*
set "rc=%errorlevel%"
if "%~1"=="" pause
exit /b %rc%
