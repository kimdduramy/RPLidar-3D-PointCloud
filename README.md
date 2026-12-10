# 청미프 — 핸드헬드 LiDAR 3D 스캐너

삼각대 위의 **RPLIDAR A1**을 **28BYJ-48 스테퍼 모터**로 기울여 가며(0°→90°) 찍고,
여러 위치에서 찍은 결과를 **ICP**로 이어 붙여 실내 공간을 3D로 만드는 프로젝트.

- 라즈베리파이 5: 측정만 (라이다 + 모터) → CSV 저장
- 노트북: 보기(2D/3D) + 합치기 (Open3D)

> 이 저장소는 [ziqiangg/RPLidar-3D-PointCloud](https://github.com/ziqiangg/RPLidar-3D-PointCloud)를 포크해서
> 우리 장비에 맞게 새로 정리한 버전이에요. "모터로 한 각도씩 돌리며 한 장씩 찍어 3D로 쌓는" 구조와
> 여러 바퀴의 중앙값으로 한 장을 만드는 방법은 원본의 `robust_3d_scan_module.py`를 참고했어요.
> 원본의 서보+Pico, MQTT 통신, 웹캠 파노라마, AI 분류(RandLA-Net)는 뺐어요.

## 폴더 구성

```
config.yaml            설정 (핀 번호, 기울기 범위, 장착 치수) ← 여기만 고치면 됨
rpi/scan_station.py    [파이] 한 위치에서 3D 스캔 → data/posNN.csv
rpi/test_stepper.py    [파이] 모터만 따로 시험
rpi/stepper.py         [파이] 28BYJ-48 제어
laptop/view2d.py       [노트북] 2D 평면도로 빠른 확인 (ultra_simple 출력도 가능)
laptop/view3d.py       [노트북] 3D 보기
laptop/merge_icp.py    [노트북] 여러 위치 합치기 → merged.ply
chungmi/               공용 코드 (3D 변환, CSV 읽기/쓰기)
docs/CSV_FORMAT.md     팀 공용 CSV 형식
```

## 배선

| ULN2003 보드 | 라즈베리파이 5 |
|---|---|
| IN1 | GPIO17 (핀 11) |
| IN2 | GPIO18 (핀 12) |
| IN3 | GPIO27 (핀 13) |
| IN4 | GPIO22 (핀 15) |
| − (GND) | GND (핀 6) — **모터 전원 GND와도 같이 연결** |
| + (5V) | 외부 5V 권장 (18650 → 5V 승압 모듈) |

라이다는 USB로 파이에 연결 (`/dev/ttyUSB0`). 아두이노·Pico는 필요 없음.

## 라즈베리파이 — 처음 한 번

```bash
git clone https://github.com/kimdduramy/rplidar-3d-pointcloud.git
cd rplidar-3d-pointcloud
python3 -m venv --system-site-packages .venv
source .venv/bin/activate
pip install -r requirements_rpi.txt
```

그다음 모터 확인:

```bash
python rpi/test_stepper.py
```
- 30° 위로 기울어지면 OK. 반대로 가면 `config.yaml`의 `invert: true`
- 각도기로 재서 30°가 아니면 `steps_per_rev` 또는 `gear_ratio` 조정

## 측정할 때마다

PowerShell에서 파이 접속:
```bash
ssh bsraspberryy@192.168.137.210
cd rplidar-3d-pointcloud
source .venv/bin/activate
```

1. 장치를 **수평(0°)**에 맞춰두기 (리밋 스위치가 없어서 켤 때 위치가 기준)
2. 위치 1에서:
   ```bash
   python rpi/scan_station.py --position 1
   ```
   46장 찍고 자동으로 0°로 돌아옴 → `data/pos01.csv`
3. 장치를 옮기고 (줄자로 이동 거리 재두기) `--position 2`, `3` ...
4. 기울기 0°에서 한 장만 빠르게 찍어보기: `python rpi/scan_station.py --position 99 --sweep 0 0 1`

## 노트북

처음 한 번: 이 저장소를 받고 `pip install -r requirements_laptop.txt`

```bash
# 파이에서 파일 가져오기 (PowerShell, 저장소 폴더에서)
mkdir data
scp bsraspberryy@192.168.137.210:~/rplidar-3d-pointcloud/data/*.csv data/

python laptop/view2d.py data/pos01.csv            # 2D 확인
python laptop/view3d.py data/pos01.csv            # 3D 보기
python laptop/merge_icp.py data/pos01.csv data/pos02.csv --init init_pose.yaml
python laptop/view3d.py merged.ply
```

`init_pose.yaml`(대략 이동량)은 [docs/init_pose_example.yaml](docs/init_pose_example.yaml) 참고. 없어도 되지만 있으면 잘 붙어요.

## 실제로 재서 넣어야 하는 값 (`config.yaml`의 `geometry`)

- `lidar_height_mm`: 틸트 회전축 ↔ 라이다 회전 중심 거리
- `axis_yaw_deg`: 라이다 0° 방향(본체 삼각형 표시)과 틸트축 사이 각도. 0°를 틸트축 방향으로 맞춰 달면 0
- `tripod_height_mm`: 바닥 ↔ 틸트축 높이 (넣으면 바닥이 z=0)

## 알아둘 점

- **0°→90°만 돌리면 공간의 절반만 찍혀요.** 스캔 평면이 축을 중심으로 90° 도는 동안 "위-왼쪽"과 "아래-오른쪽" 쪽만 지나가거든요.
  모든 방향을 찍으려면 `end_deg: 180`(장치가 허락하면)으로 하거나, 같은 자리에서 장치를 180° 돌려 한 번 더 찍으면 돼요.
- 측정 중 사람이 지나가면 그대로 점으로 찍혀요.
- 이 코드는 가짜 라이다·가짜 GPIO로 만든 가상 방(8m×6.5m)에서 두 위치를 찍고 합치는 것까지 시험했어요
  (ICP 결과: 실제 이동 2.00m/30° → 계산 2.00m/29.97°). **실제 장비에서는 아직 안 돌려봤어요.**
