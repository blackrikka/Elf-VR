# ELF VR

저가형 경량 VR 헤드셋 프로젝트입니다. 3D 프린트 셸, Android 기반 SBC(RK3576), ESP32-S3 센서 허브와 BLE 컨트롤러를 조합합니다. PC에는 USB-C 테더(유선) 또는 Wi-Fi 6(무선)으로 연결해 스트리밍합니다. 예산이 가장 중요한 설계 제약입니다.

> **가상 설계안 · 미검증 (r1).** 부품 호환성과 핀 배치는 구매 전 데이터시트와 보드 회로도로 검증해야 합니다. 예산은 재확정이 필요합니다.

## 현재 설계 (r1)

| 항목 | 내용 |
|---|---|
| 헤드셋 연산 | SBC RK3576 4 GB (ROCK 4D급), Android 14(AOSP) 목표, OpenXR 런타임 |
| 헤드셋 센서 | ESP32-S3 mini 센서 허브 + ICM-45686 모듈(핀헤더형, SPI), ESKF 1 kHz, USB HID로 SBC에 전송 |
| 디스플레이 | 5.5–6″ 2K급 LCD (≥90 Hz), HDMI→MIPI 드라이버, 실효 ≈14 PPD |
| 컨트롤러 ×2 | ESP32-S3 mini + ICM-45686 모듈 + 썸스틱·트리거·버튼, BLE로 방향 값 전송 (≤ ~250 Hz) |
| IMU 결정 | TDK ICM-45686 모듈(핀헤더형)을 헤드셋·컨트롤러 3개 모두에 사용. 커스텀 PCB·평가 보드 없음. 모듈 핀맵·레귤레이터는 구매 전 확인 |
| 추적 | 3DoF (헤드·컨트롤러). 6DoF는 Phase 2 (카메라) |
| 연결 | 유선: USB-C 테더, 무선: Wi-Fi 6 |
| 무게 | 헤드셋 ≈ 527 g (목표 ≤ 550 g), 컨트롤러 ≈ 50 g/개 |
| 예산 | 최저가 ₩327,000, 중앙값 ≈ ₩374,500, 상한 ₩422,000 — **목표 ₩250,000–299,999 미달(최저가 기준 ₩27,001 초과), 재확정 필요**. 목표 성능과 예산은 [docs/BOM.md](docs/BOM.md) §10 |

자세한 내역은 [docs/BOM.md](docs/BOM.md)를, 연결 구조와 배선·실장 가이드는 [docs/ARCHITECTURE.md](docs/ARCHITECTURE.md)를 참고하세요.

## 단계별 로드맵

| 단계 | 내용 | 추가 비용 (₩) | 추적 자유도 | 상태 |
|---|---|---|---|---|
| Phase 0 (r0) | Pico + BNO085 PC 유선 프로토타입 | — | 3DoF | 폐기 (r1에서 제외) |
| Phase 1 (r1) | SBC 헤드셋 + 센서 허브 + 컨트롤러 ×2 + 유선/무선 스트리밍 | 327,000–422,000 (합계) | 3DoF | 설계 중, 예산 재확정 필요 |
| Phase 2 | + OV9281 카메라 ×4 (6DoF SLAM) | +70,000–110,000 | 6DoF | 예산 밖 |

Android용 OpenXR 런타임(Monado 후보)과 Virtual Desktop 호환성은 가장 큰 위험으로, 먼저 검증합니다. 목록은 [docs/ARCHITECTURE.md](docs/ARCHITECTURE.md) §7을 참고하세요.

## 배선·실장 원칙

웨어러블 빌드에는 브레드보드를 쓰지 않습니다. 브레드보드는 벤치 bring-up에만 씁니다. 납땜 점대점 배선과 만능기판을 쓰고, IMU 보드는 프린트 보스에 나사로 고정합니다(핫글루 금지). 상세 가이드는 [docs/ARCHITECTURE.md](docs/ARCHITECTURE.md) §6에 있습니다.

## 저장소 구조

```
Elf-VR/
├── README.md                  # 이 문서
├── docs/
│   ├── BOM.md                 # 부품 목록 (KRW, r1 기준) · 예산 상태
│   ├── ARCHITECTURE.md        # r1 구조, 데이터 흐름, 배선·실장 가이드, 위험
│   ├── VERIFICATION.md        # r1 인수 체크리스트
│   └── design/
│       ├── elf_vr_viewer.html # 3D 구상도 · 회로도 A/B/컨트롤러 · 무게·전력·비용 뷰어
│       └── NETLIST.md         # 시트 A/B/C 넷리스트
├── hardware/
│   ├── README.md              # 셸 파라미터, STL 내보내기 방법
│   └── shell/
│       └── elf_shell.scad     # 파라메트릭 OpenSCAD 헤드셋 셸
├── firmware/                  # 센서 펌웨어 (진행 중, firmware 작업에서 관리)
│   └── imu/
│       ├── README.md          # IMU 리더 사용법
│       └── read_imu.py        # IMU 읽기 스크립트 (시뮬레이션 모드 포함)
├── tools/                     # 보조 도구
│   ├── stl_to_json.py         # STL → JSON 변환
│   └── eskf_sim.py            # ESKF 시뮬레이션 (진행 중, firmware 작업에서 관리)
├── os/
│   └── README.md              # OS 이미지 빌드 계획 (TODO)
└── .gitignore
```

`firmware/sensor_hub`(ESP32-S3 센서 허브 펌웨어)는 firmware 작업에서 추가 중입니다.

## 개발 역할 분담

- 기획 및 검증(planning/verification): Sonnet 5.5
- 구현(implementation): Haiku 5.5

## 빠른 시작

셸 파라미터 확인 및 STL 생성은 [hardware/README.md](hardware/README.md)를, IMU 시뮬레이션 실행은 [firmware/imu/README.md](firmware/imu/README.md)를 참고하세요.

```bash
python3 firmware/imu/read_imu.py --simulate --seconds 2
```

3D 구상도와 회로도는 `docs/design/elf_vr_viewer.html`을 브라우저로 열어 확인합니다.

## 라이선스

미정.
