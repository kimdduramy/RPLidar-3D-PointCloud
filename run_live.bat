@echo off
chcp 65001 >nul
cd /d "%~dp0"
set "PY=python"
where py >nul 2>&1 && set "PY=py"
if exist ".venv\Scripts\python.exe" set "PY=.venv\Scripts\python.exe"
%PY% -c "import numpy, scipy, yaml" >nul 2>&1
if errorlevel 1 (
  echo 실시간 지도에 필요한 패키지를 설치합니다.
  %PY% -m pip install numpy scipy pyyaml
  if errorlevel 1 goto fail
)
%PY% rpi\record_live.py --open
if not errorlevel 1 exit /b 0
:fail
pause
