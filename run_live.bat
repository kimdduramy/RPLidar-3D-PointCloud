@echo off
rem 청미프 실시간 2D 지도 켜기 — 더블클릭하세요 (파이에서는 record_2d.py --live)
rem 라이다 없이 시연하려면: run_live.bat --replay recordings\walk17.csv --loop
chcp 65001 >nul
cd /d "%~dp0"

set PY=
py -c "import sys" >nul 2>&1 && set PY=py
if not defined PY python -c "import sys" >nul 2>&1 && set PY=python
if not defined PY (
  echo 파이썬을 찾지 못했어요. python.org에서 파이썬을 설치해 주세요.
  pause
  exit /b 1
)

%PY% laptop\live2d.py %*
if errorlevel 1 (
  echo.
  echo 오류로 꺼졌어요. 위 내용을 확인하세요.
  echo 패키지가 없다는 오류면: %PY% -m pip install -r requirements_laptop.txt
  pause
)
