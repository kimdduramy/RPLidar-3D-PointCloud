# 실험 녹화와 지도 모음

2026년 12월 16일에 모은 106개 파일을 원래 이름과 내용대로 보관했어요. 폴더 날짜는 정리한 날이에요. [파일 목록과 SHA256](files.csv)에서 원본이 같은지 확인할 수 있어요.

| 폴더 | 내용 | 파일 수 |
| --- | --- | ---: |
| [walk](walk/) | walk 녹화와 2D·3D 결과 | 31 |
| [measurements](measurements/) | a·ptest 녹화, 센서 시간 연결 정보, 지도와 구간별 결과 | 53 |
| [live](live/) | 실시간 지도에서 받은 예비 녹화 | 22 |

[미리보기 19장](previews/)은 지도와 경로 CSV 또는 3D 점과 경로로 다시 그렸어요. 원본 106개와 구분해 두었어요. 2D와 3D를 각각의 설정으로 재계산한 결과는 달라질 수 있어요. 기울인 채 찍은 녹화의 수평 2D 결과는 실제 이동 거리와 크게 다를 수 있어요.

- [walk20 지도](previews/walk20_map.png) · [ptest1 지도](previews/ptest1_map.png) · [ptest2 3D](previews/ptest2_single_3d.png)
- ptest2는 같은 폴더에 구간별 HTML을 함께 내려받고 ptest2_single_3d.html을 브라우저에서 열면 구간 사이를 이동할 수 있어요. 각 구간의 기준점이 달라요.
- imu.json은 시각을 맞추는 정보예요. 이 모음에 폰 센서 원본 CSV는 들어 있지 않아요.
