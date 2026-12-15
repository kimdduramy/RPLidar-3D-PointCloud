#!/bin/bash
# 파이 조종 프로그램(rpi/pi_agent.py)을 "파이가 켜지면 저절로 실행"되게 설치 — 처음 한 번만
#   bash rpi/install_agent.sh
# 지우기: sudo systemctl disable --now chungmi-agent && sudo rm /etc/systemd/system/chungmi-agent.service
set -e
cd "$(dirname "$0")/.."
REPO="$(pwd)"
PY="$REPO/.venv/bin/python"
if [ ! -x "$PY" ]; then
  echo "⚠ $REPO/.venv 가 없어요. docs/RUN_2D.md의 '라즈베리파이 설치'를 먼저 해 주세요."
  exit 1
fi
USER_NAME="$(whoami)"
echo "설치: $REPO (사용자 $USER_NAME) — sudo 비밀번호를 물으면 파이 비밀번호를 입력하세요"
sudo tee /etc/systemd/system/chungmi-agent.service >/dev/null <<UNIT
[Unit]
Description=청미프 파이 조종 프로그램 (노트북 GUI용)
After=network-online.target
Wants=network-online.target

[Service]
User=$USER_NAME
WorkingDirectory=$REPO
ExecStart=$PY -u $REPO/rpi/pi_agent.py
Restart=always
RestartSec=2

[Install]
WantedBy=multi-user.target
UNIT
sudo systemctl daemon-reload
sudo systemctl enable chungmi-agent >/dev/null 2>&1
sudo systemctl restart chungmi-agent
sleep 2
if systemctl is-active --quiet chungmi-agent; then
  echo "✔ 설치 끝 — 이제 파이를 켜기만 하면 노트북 GUI에서 녹화를 조종할 수 있어요."
else
  echo "✘ 실행이 안 됐어요. 아래 내용을 확인하세요:"
  sudo journalctl -u chungmi-agent -n 20 --no-pager
  exit 1
fi
