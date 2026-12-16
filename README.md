# indoor_drone

스마트폰(Galaxy S24) + 순정 STM32 로 만드는 실내 드론. 폰이 카메라와 IMU 로 위치를 잡고 자세 제어까지 계산한다.

**지금 있는 것은 위치 추적 앱과 PC 뷰어까지다.** 기체, STM32 펌웨어, 실제 비행은 아직 없다.

| 폴더 | 내용 |
|---|---|
| `vio_app/` | 안드로이드 앱. ARCore 위치 추적(뒤 카메라 + IMU) + ArUco 태그 보정 + 앞 카메라(천장), 녹화, CSV 기록, 호버 제어 계산 |
| `pc_viewer/` | PC 뷰어. 3D 위치·경로·속도, 앞뒤 카메라 영상 |
| `tags/` | 바닥·벽에 붙일 ArUco 태그 만들기 |

## 빠른 시작

### 1. 앱 빌드 (WSL 또는 Linux, Gradle 없음)

`~/android-sdk` 에 platform-35 와 build-tools 35(폴더 이름 `android-15`)가 필요하다.

```bash
git clone https://github.com/gyumingim/indoor-drone.git && cd indoor-drone/vio_app
./fetch_libs.sh      # ARCore / OpenCV 라이브러리 받기
./build.sh           # 서명 키가 없으면 새로 만든다
adb install -r build/vio.apk
```

서명 키(`vio.keystore`)는 저장소에 없다. 처음 빌드할 때 자기 키가 생기고, 계속 같은 키를 써야 앱이 덮어 설치된다. 다른 키로 설치한 앱이 있으면 먼저 지운다.

### 2. 태그 출력

```bash
cd tags && python make_tags.py 24     # DICT_4X4_50, 한 변 150 mm
```

출력한 뒤 한 변이 실제로 150 mm 인지 자로 잰다.

### 3. PC 뷰어

```bash
cd pc_viewer
export ADB=/path/to/adb               # Windows PowerShell: $env:ADB="C:\...\adb.exe"
python vio_bridge.py                  # http://localhost:8794/
```

`vio_bridge.py` 의 기본 adb 경로는 만든 사람 PC 용이다. **`ADB` 를 꼭 설정할 것.**

## 좌표

- X 오른쪽, Y 위, Z 뒤(앞 = −Z). 원점은 태그 0번 중심.
- 기수는 폰 윗변이다. 폰은 화면이 위로 가게 눕혀 단다 (뒤 카메라 → 바닥, 앞 카메라 → 천장).
- 태그 지도: 폰 `/sdcard/Android/data/com.indoordrone.vio/files/tagmap.json`. 없으면 태그 번호 i 를 열 i%6, 행 i/6, 0.5 m 간격 격자로 본다.
- 기록은 같은 폴더의 `log_*.csv`, 녹화는 `rec_*.mp4` (ARCore 데이터셋).

## 코드 지도 (`vio_app/src/com/indoordrone/vio/`)

| 파일 | 역할 |
|---|---|
| `MainActivity.java` | 앱 본체, ARCore 세션 |
| `ArucoTracker.java` | 태그 찾기와 위치 보정 |
| `FrontCam.java` | 앞 카메라 |
| `HoverCtl.java` | 자세 → 모터 4개 추력 계산 |
| `PoseServer.java`, `FrameServer.java` | 위치·영상을 PC 로 보내기 |

## 정한 구조 (2026-10-15)

- **제어 계산은 폰에서** 한다. STM32(IMU 없음)는 받은 추력을 ESC 로 내보내기만 한다.
- STM32 에 반드시 넣을 것: 명령이 30~50 ms 끊기면 모터 정지, 추력 상한, 급변 제한.
- 폰에서 잰 값(10초): 제어 125 Hz, 계산 평균 0.012 ms, 센서 → 추력 평균 약 2 ms, 최대 5~9 ms.
- 비행 중에는 폰 무선을 끈다. 센서가 42 ms 멈추는 경우가 있었다.

## 이어서 할 일

1. STM32 펌웨어: USB 로 추력 받기 + ESC 출력 + 위 안전장치
2. **프로펠러를 뺀 상태**로 폰 → STM32 → ESC 지연 측정
3. 제어 주기 높이기 (자이로 500 Hz, 실시간 오디오 스레드)
4. 기체 제작, 진동 속에서 위치 추적이 유지되는지 확인

관련: 같은 폰으로 공간을 스캔하는 [StereoDepthSeg](https://github.com/gyumingim/StereoDepthSeg)
