# indoor_drone

스마트폰(Galaxy S24) + 순정 STM32 로 만드는 실내 드론. 지금 들어 있는 것은 위치 추정과 확인 도구다.

| 폴더 | 내용 |
|---|---|
| `vio_app/` | 안드로이드 앱 (VIO Pose). ARCore VIO(후면 카메라 + IMU) + 바닥·벽 ArUco 태그 보정 + 전면 카메라(천장) VO, 녹화, CSV 로그, 드론/스캐너 모드(태그 지도 자동 학습) |
| `pc_viewer/` | PC 뷰어. `python vio_bridge.py` → http://localhost:8794/ (3D 위치·경로·속도 벡터, 전·후면 카메라 영상) |
| `tags/` | ArUco 태그 출력 (`python make_tags.py 24`, DICT_4X4_50, 150 mm) |

## 빌드 (WSL, Gradle 없음)
```bash
cd vio_app
./fetch_libs.sh      # ARCore / OpenCV AAR 받기 (git 에 없음)
./build.sh           # ~/android-sdk (platform-35, build-tools 35 → android-15/) 필요
adb install -r build/vio.apk
```
서명 키 `vio_app/vio.keystore` (디버그용, 비밀번호 android). 같은 키로 서명해야 덮어 설치된다.

## 좌표
- 바닥 좌표: X 오른쪽, Y 위, Z 뒤(앞 = −Z). 원점 = 태그 0번 중심.
- 기수 = 폰 윗변. 폰을 화면이 위로 가게 눕혀서 장착 (후면 카메라 → 바닥, 전면 → 천장).
- 태그 지도: 폰 `/sdcard/Android/data/com.indoordrone.vio/files/tagmap.json` (없으면 바닥 격자 규칙: id i → 열 i%6, 행 i/6, 0.5 m 간격).
- 로그: 같은 폴더 `log_*.csv`, 녹화 `rec_*.mp4` (ARCore 데이터셋, 영상 + IMU).

## 구조 결정 (2026-10-15)
- **제어 계산은 폰에서** (자세 → 4개 모터 추력, `HoverCtl.java`). STM32(순정, IMU 없음)는 받은 추력을 ESC로 내보내기만 한다.
- STM32 쪽에 반드시 넣을 것: 감시견 (명령이 30~50 ms 끊기면 모터 정지), 추력 상한, 급변 제한.
- 측정 (폰 안, 10 s): 제어 125 Hz (회전벡터 기준), 계산 평균 0.012 ms, 센서→추력 평균 약 2 ms · 최대 5~9 ms. STM32까지 합계 추정 평소 3~5 ms.
- 개선 후보: 자이로 500 Hz 기준 루프, AAudio 실시간 스레드에서 계산, USB 바쁜 대기 전송. 비행 중 무선은 끔 (센서 경로 42 ms 멈춤 회피).
