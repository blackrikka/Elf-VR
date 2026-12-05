# ELF VR 넷리스트 (가상 설계, r1)

> **가상 설계안 — 부품 호환성·핀 배치는 구매 전 데이터시트와 보드 회로도로 검증 필요.**
> 미검증 상태이며, 아래 표는 `elf_vr_viewer.html` 회로도(시트 A, 시트 B, 시트 C)와 동일한 연결만 담습니다.
> GPIO 번호는 ESP32-S3 mini 보드 기준 **예시**입니다. ICM-45686 모듈(핀헤더형)의 핀 배치는 **미확인**이며 구매 전 모듈 사양으로 확인해야 합니다.

표기 규칙: `부품.핀`. 핀 번호가 정해지지 않은 항목은 `(핀 미정)`으로 적었습니다.

---

## 시트 A — 센서 허브 (ESP32-S3 mini + ICM-45686 모듈)

| 넷 이름 | 출발 (부품.핀) | 도착 (부품.핀) | 비고 |
|---|---|---|---|
| USB_D+ | SBC.USB-A#1 (D+) | ESP.USB D+ (GPIO20) | HID 1 kHz 목표 |
| USB_D- | SBC.USB-A#1 (D−) | ESP.USB D− (GPIO19) | |
| 5V_ESP | SBC.USB-A#1 (5V) | ESP.5V (VBUS) | ESP 보드 전원 |
| GND | SBC.USB-A#1 (GND) | ESP.GND | 공통 GND |
| SPI_CS | ESP.GPIO10 | IMU.CS | 예시 배정 |
| SPI_MOSI | ESP.GPIO11 | IMU.SDI (MOSI) | 예시 배정 |
| SPI_SCLK | ESP.GPIO12 | IMU.SCLK | 예시 배정, 4–8 MHz 목표 |
| SPI_MISO | IMU.SDO (MISO) | ESP.GPIO13 | 예시 배정 |
| IMU_INT1 | IMU.INT1 | ESP.GPIO4 | 인터럽트, IMU → ESP |
| 3V3_VDD | ESP.3V3 | IMU.VDD | 모듈의 레귤레이터/레벨 변환 유무와 SPI·I2C 지원 확인 후 3V3 직결 여부 결정 |
| 3V3_VDDIO | ESP.3V3 | IMU.VDDIO | 위와 동일 확인 |
| VDD_TAP | IMU.VDD | C1.+, C2.+ | VDD 레일 탭 (보드 내장 레귤레이션이면 C1·C2 생략 가능) |
| GND_BUS | C1.−, C2.− | GND 플래그 | 디커플링 귀환 |
| C1 | VDD–GND | 100 nF | 근접 배치 (보드 내장 시 생략 가능) |
| C2 | VDD–GND | 1 µF | 근접 배치 (보드 내장 시 생략 가능) |

**시트 A 주의:** ICM-45686 모듈의 핀 이름과 배치는 시트 표기와 다를 수 있습니다. 구매 전 모듈 사양으로 재확인합니다.

---

## 시트 B — 전원 · SBC RK3576 (Phase 1, 독립형)

### B-1. 전원 체인

| 넷 이름 | 출발 (부품.핀) | 도착 (부품.핀) | 비고 |
|---|---|---|---|
| BAT_B+ | BAT.B+ | BMS.B+ | 2S 셀 직렬 상단 (최대 8.4 V) |
| BAT_BMID | BAT.B-mid | BMS.B-mid | 셀 중간 탭 (밸런스) |
| BAT_B- | BAT.B- | BMS.B- | 셀 직렬 하단 |
| CHG+ | CHG_JACK.+ (DC 8.4 V) | BMS.P+ | 충전 경로 (BMS 매뉴얼 확인) |
| CHG- | CHG_JACK.- | BMS.P- | 충전 경로 |
| PACK+ | BMS.P+ | SW1.1 | 방전 출력 (+) |
| SW_F1 | SW1.2 | F1.1 | 슬라이드 스위치 → 5 A 퓨즈 |
| VBAT_BUCK | F1.2 | BUCK.VIN+ | VIN 6–8.4 V |
| PWR_GND | BMS.P- | BUCK.VIN- | 귀환(GND) |
| 5V_RAIL | BUCK.5V+ | SBC.5V (pin2), SBC.5V (pin4) | 5 V 공급. 보드별 전원 입력 확인 |
| 5V_DRV_F2 | 5V_RAIL | F2.1 | 드라이버 보드 전용 퓨즈 |
| 5V_DRV | F2.2 | DRV.5V_IN | 1.5 A 퓨즈 F2 경유 |
| GND | BUCK.5V- | SBC.GND, DRV.GND | 공통 GND (귀환) |

### B-2. 디스플레이 / 팬 / 영상

| 넷 이름 | 출발 (부품.핀) | 도착 (부품.핀) | 비고 |
|---|---|---|---|
| HDMI_SHORT | SBC.HDMI_OUT | DRV.HDMI_IN | 짧은 HDMI 케이블 |
| MIPI_FPC | DRV.MIPI_OUT | LCD.MIPI_IN | FPC 케이블 |
| FAN_5V | SBC.5V (헤더) | FAN.+ | 40 mm 팬 5 V |
| FAN_GND | SBC.GND (헤더) | FAN.- | |
| FAN_PWM (선택, 점선) | SBC.GPIO (핀 미정) | Q1.GATE | 로직 레벨 MOSFET 경유 PWM. 드레인/소스 배선 미정 |

### B-3. 데이터 · 센서 허브 · 카메라 · 무선 · 컨트롤러

| 넷 이름 | 출발 (부품.핀) | 도착 (부품.핀) | 비고 |
|---|---|---|---|
| USB_SENSOR | SBC.USB-A#1 | SENSOR_HUB.USB | 센서 허브 (시트 A, ESP32-S3 mini) HID |
| CAM1_USB (Phase 2, 점선) | CAM1.USB | HUB.DN1 | OV9281 USB 글로벌 셔터 |
| CAM2_USB (Phase 2, 점선) | CAM2.USB | HUB.DN2 | |
| CAM3_USB (Phase 2, 점선) | CAM3.USB | HUB.DN3 | |
| CAM4_USB (Phase 2, 점선) | CAM4.USB | HUB.DN4 | |
| HUB_UP (Phase 2, 점선) | HUB.UP | SBC.USB-A#2 | USB 허브 경유 |
| USB_C_OTG | SBC.USB-C (OTG) | PC.USB | 유선 테더 모드, USB 데이터 케이블 |
| WIFI_LINK (점선) | SBC.ANT (Wi-Fi 6 / BT 5.0) | RTR.WLAN (PC + Wi-Fi 6 라우터) | 무선 스트리밍 (HEVC). 클라이언트 직접 개발 필요 |
| ETH | RTR.LAN | RTR.ETH (PC 유선 연결) | 라우터 ↔ PC 유선 이더넷 |
| BLE_LINK (점선) | SBC.BT 5.0 | CTRL_L.BLE, CTRL_R.BLE | 컨트롤러 ×2. 융합 방향 ≤ ~250 Hz |

### 전력 콜아웃

- 전형적 소비 ≈ 3 A @ 5 V, 피크 ≈ 5 A @ 5 V
- 강압 컨버터 정격 6 A 선택 (피크 대비 여유)

---

## 시트 C — 컨트롤러 1개 (ESP32-S3 mini + ICM-45686 모듈, 좌·우 동일)

| 넷 이름 | 출발 (부품.핀) | 도착 (부품.핀) | 비고 |
|---|---|---|---|
| THUMB_X | STICK.X | ESP.GPIO1 | ADC 입력, 예시 배정 |
| THUMB_Y | STICK.Y | ESP.GPIO2 | ADC 입력, 예시 배정 |
| THUMB_SW | STICK.SW | ESP.GPIO5 | 누름 스위치, 예시 배정 |
| TRIG_ADC | TRIGGER.ADC | ESP.GPIO3 | ADC 또는 스위치 (예시) |
| BTN_A | BTN_A | ESP.GPIO6 | 디지털 입력, 예시 배정 |
| BTN_B | BTN_B | ESP.GPIO7 | 디지털 입력, 예시 배정 |
| SPI_CS | ESP.GPIO10 | IMU.CS | 헤드셋 시트 A와 동일 핀 계획 |
| SPI_MOSI | ESP.GPIO11 | IMU.SDI (MOSI) | 헤드셋과 동일 |
| SPI_SCLK | ESP.GPIO12 | IMU.SCLK | 헤드셋과 동일 |
| SPI_MISO | IMU.SDO (MISO) | ESP.GPIO13 | 헤드셋과 동일 |
| IMU_INT1 | IMU.INT1 | ESP.GPIO4 | 헤드셋과 동일 |
| 3V3 | REG.OUT | ESP.3V3, IMU.VDD | 3V3 레귤레이터 출력 |
| GND | ESP.GND | IMU.GND, 부품 GND | 공통 귀환 |
| C1 | 3V3–GND | 100 nF | IMU 근접 배치 |
| C2 | 3V3–GND | 1 µF | IMU 근접 배치 |
| VBAT | LIPO.+ | CHG.BAT+ | 3.7 V 단셀 400 mAh |
| VBAT_GND | LIPO.− | CHG.BAT− | |
| CHG_OUT | CHG.OUT+ | REG.IN+ | 충전·보호 모듈 출력 |
| CHG_OUT_GND | CHG.OUT− | REG.IN− | |
| CHG_USB | CHG.USB-C 5 V | (외부 충전기) | USB-C 5 V 충전 입력 |
| BLE_LINK (점선) | ESP.BLE | SBC.BT 5.0 | 융합 방향 ≤ ~250 Hz (원시 샘플은 저속 옵션) |

**시트 C 주의:**
- LiPo 말기 전압 ≈ 3.2 V에서 LDO는 3.3 V를 유지할 수 없습니다. 벅-부스트 또는 저드롭 레귤레이터를 검증해야 합니다.
- ESP32-S3 mini 보드의 3V3 핀이 입력(보드 LDO 우회)인지 출력인지 보드 매뉴얼로 확인합니다.
- IMU 모듈의 레귤레이터·레벨 변환 유무 확인 후 C1·C2 생략 여부 결정.

---

## 전력 예산 (Power budget)

| 항목 | 전력 (W) | 비고 |
|---|---|---|
| SBC RK3576 | 8 – 12 | r0 추정 유지, 실측 필요 |
| 패널 + 드라이버 보드 | 3 – 4 | |
| 팬 (40 mm) | 1 | |
| ESP32-S3 센서 허브 + ICM-45686 모듈 | 0.3 – 0.5 | 모듈 소비 전력 미확인 |
| **합계 (전형)** | **≈ 12 – 18** | 헤드셋 기준. 컨트롤러 각 ≈ 0.3 W는 제외 |

| 배터리 항목 | 값 | 계산 |
|---|---|---|
| 셀 구성 | 2S 18650, 3000 mAh 2개 | |
| 공칭 에너지 | 22.2 Wh | 7.4 V × 3.0 Ah |
| 사용 가능 에너지 | ≈ 18 Wh | 22.2 × 0.9 × 0.9 |
| 런타임 (계산) | ≈ 1.0 – 1.5 h | 18 Wh ÷ 12–17 W |

---

## 무게 추정 (Weight estimate)

| 구분 | 추정 (g) | 목표 (g) | 비고 |
|---|---|---|---|
| 앞면 본체 | 295 | 280 – 320 | 렌즈 30, 패널 50, 드라이버 20, FPC 3, ESP32-S3 2, IMU 모듈 5 (추정), 폼 패드 20, 스트랩 25, 셸 80, 케이블 45, 기타 15 |
| 후면 팩 | 232 | ≈ 230 | SBC 45, 배터리 95, BMS 8, 벅 10, 팬 8, 스위치·퓨즈 6, 후면 배선 10, 하우징 35, 마운트 15 |
| **헤드셋 합계 (앞면 + 후면)** | **527** | **≤ 550** | |
| Phase 2 카메라 (선택) | 20 | | OV9281 × 4, 개당 5 g |
| 헤드셋 + Phase 2 | 547 | ≤ 550 | |
| 컨트롤러 1개 (구성 합계) | 50 | | ESP32-S3 2, IMU 모듈 5, 썸스틱 3, 트리거·버튼 2, LiPo·충전·레귤레이터 11, 그립 셸·나사 27. 2개 ≈ 100 g, 헤드셋 합계와 별도 |

---

## 비용 (KRW, 대략치)

비용 상세는 [docs/BOM.md](../BOM.md)를 기준으로 합니다. 요약:

| 구분 | 합계 (₩) |
|---|---|
| 헤드셋 | 240,000 – 310,000 |
| 컨트롤러 ×2 | 82,000 – 100,000 |
| USB-C 케이블 | 5,000 – 12,000 |
| **합계 (Phase 1, r1)** | **327,000 – 422,000** (목표 ₩250,000–299,999 미달, 예산 재확정 필요) |
| Phase 2 카메라 ×4 (예산 밖) | 70,000 – 110,000 |

---

## 확인 필요 항목 (불일치 및 미정)

1. **ICM-45686 모듈(핀헤더형) 핀맵·전압:** 핀헤더 배치, 크기(3D 가정 25×25×3 mm), 온보드 레귤레이터, 레벨 변환 유무, SPI·I2C 지원은 **구매 전 모듈 사양 확인 필요**. 시트 A·C 핀 이름은 예시입니다.
2. **ESP32-S3 mini 핀맵:** GPIO 배정(SPI 10–13, INT1 4, 컨트롤러 입력 1·2·3·5·6·7)은 예시. 보드 핀맵으로 확인.
3. **팬 PWM 드레인·소스 배선:** 스펙에 없으므로 미정.
4. **SBC 전원 핀:** RK3576 보드 입력(Type-C 또는 헤더)과 핀 배치는 보드 매뉴얼로 확인.
5. **충전 경로:** 충전 잭을 BMS P+/P− 공용으로 가정. BMS 모델별 확인 필요.
6. **컨트롤러 3V3 레귤레이터:** LiPo 말기 전압에서 LDO 불가 가능성. 레귤레이터 방식 미확정.
7. **내부 배선·스위치·퓨즈 원가:** 일부 항목(스위치·퓨즈·후면 배선)은 BOM 묶음 밖이며 예산 확인 필요.
