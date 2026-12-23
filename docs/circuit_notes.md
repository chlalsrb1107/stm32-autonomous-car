# CAR_BOARD 회로도 — 설명 및 검토 사항

작성: 2026-11-10 새벽 (Claude, Capture 자동 작성)
프로젝트: `hardware/car_board/schematic/CAR_BOARD.opj` (SCHEMATIC1 / PAGE1, 22×17in 한 장)
넷리스트: `hardware/car_board/netlist/` (pstchip / pstxprt / pstxnet.dat) — 오류 0, 경고 7(부품 이름 31자 잘림, 무해)
BOM: `hardware/car_board/schematic/CAR_BOARD_BOM.csv`

## 검증 결과
- Capture 안의 핀→넷 연결 153개를 설계 데이터와 1:1 대조: **불일치 0**
- 생성된 Allegro 넷리스트를 설계 데이터와 대조: **부품 48/48, 넷 36/36 일치, 불일치 0** (Rev B, 2026-11-10 18시)
- 글자 겹침 검사: 넷 이름이 부품 몸체와 겹침 0, 서로 완전히 겹침 0 (헤더 핀 0.1in 간격 접촉만 남음)
  (`NC` 넷은 미사용 핀 표시 — 망고보드 넷리스트와 같은 방식, Allegro에서 연결로 취급하지 않음)
- 회로도 그림(배치·글자 겹침)은 화면으로 확인하지 못함 → **아침에 눈으로 한 번 확인 필요**

## 1. 전원 경로
```
18650×2 (BT1, 직렬은 PCB에서: CELL1+ = CELL2- = BAT_MID)
  BAT_P ─ F1 PPTC 3A ─ BAT_F ─ Q1 역접속 보호(P-MOSFET) ─ BAT_PROT ─┬─ U5 충전모듈 B+ (스위치 앞 → 전원 꺼도 충전)
                                                               └─ SW1 ─ VBAT_SW ─┬─ U3 TB6612 VM (모터)
                                                                                  ├─ U1 LM2596S → +5V ─┬─ U2 AMS1117 → +3V3
                                                                                  │                     └─ 센서 소켓 3곳 VCC
                                                                                  └─ R6/R7 분압 → VBAT_ADC (PA4)
+3V3 ─ JP1 ─ MCU_3V3 (망고보드 3.3V 레일) — 망고 USB 꽂을 때는 JP1 제거
```
- **Q1 동작**: 배터리를 바로 넣으면 몸체 다이오드로 S가 올라가 Vgs = −Vbat → MOSFET 켜짐(양방향 도통이라 충전도 가능). 거꾸로 넣으면 다이오드가 막고 Vgs ≈ 0 → 꺼짐. AO3401A Vgs 한계 ±12V > 8.4V. R8 10k는 게이트를 GND로
- 전원 LED: D1(5V, R9 1k ≈ 3mA), D2(3.3V, R10 470Ω ≈ 3mA)
- C1 220µF 전해 + C2/C12 100nF: 모터 전원(VBAT_SW)
- C3/C4: +5V, C5/C6: +3V3, C7~C9: 센서 소켓마다 100nF, C10: IMU
- 배터리 측정: 8.4V × 33k/(100k+33k) = 2.08V → 실제 전압 = ADC 전압 × 4.03

## 2. 망고보드 핀 배정 (망고보드 안에서 아무것도 안 붙은 핀만 사용)
| 망고 헤더 | MCU 핀 | 넷 | 용도 |
|---|---|---|---|
| J2.1 / J3.20 | 3.3V | MCU_3V3 | 차량 보드 3.3V 공급 (JP1 경유) |
| J2.20 / J3.1 | GND | GND | |
| J2.9 | PB6 | I2C_SCL | I2C1 SCL (IMU + 측면 센서) |
| J2.8 | PB7 | I2C_SDA | I2C1 SDA |
| J2.16 | PC10 | XSHUT_L | 좌측 센서 XSHUT / Luna 모드 |
| J2.15 | PC11 | XSHUT_R | 우측 센서 XSHUT / Luna 모드 |
| J2.14 | PC12 | TOFL_INT | 좌측 센서 인터럽트 |
| J2.13 | PD2 | TOFR_INT | 우측 센서 인터럽트 |
| J3.3 | PA4 | VBAT_ADC | ADC12_IN4 배터리 전압 |
| J3.5 | PA6 | TB_PWMA | TIM3_CH1 좌측 모터 PWM |
| J3.6 | PA7 | TB_PWMB | TIM3_CH2 우측 모터 PWM |
| J3.9 | PB0 | IMU_INT | IMU 인터럽트 |
| J3.10 | PB1 | LIDAR_DRDY | 정면 Luna 데이터 준비 |
| J3.11 | PB10 | BT_TX (Rev C) | USART3 TX → 블루투스 RXD (J12.2) |
| J3.12 | PB11 | BT_RX (Rev C) | USART3 RX ← 블루투스 TXD (J12.3) |
| J3.13 / J3.14 | PB12 / PB13 | TB_AIN1 / TB_AIN2 | 좌측 방향 |
| J3.15 / J3.16 | PB14 / PB15 | TB_BIN1 / TB_BIN2 | 우측 방향 |
| J3.19 | PC9 | TB_STBY | 드라이버 대기 (R5 10k 풀다운) |
- 사용 안 함: PC0~PC7(망고 7세그먼트 330Ω 연결), PB5/PB8/PB9(망고 LED), JTAG 핀, VBAT, PA5(여유)
- PA9/PA10/PA2/PA3(USART1/2)은 망고 헤더에 없음 → 유일한 UART(USART3)는 Rev C부터 블루투스용, 정면 Luna는 I2C

## 3. 모터
- C13(채널 A), C14(채널 B) 100nF: 모터 잡음 흡수. 커넥터 옆에 배치. PWM에서 문제가 생기면 빼도 됨(DNP)
- U3 TB6612 모듈 핀(풋프린트 번호): 1 PWMA, 2 AIN2, 3 AIN1, 4 STBY, 5 BIN1, 6 BIN2, 7 PWMB, 8 GND / 9 VM, 10 VCC(3.3V), 11 GND, 12 AO1, 13 AO2, 14 BO2, 15 BO1, 16 GND
- 채널 A = J6(앞왼쪽) + J7(뒤왼쪽) 병렬, 채널 B = J8(앞오른쪽) + J9(뒤오른쪽) 병렬
- 좌우 모터는 장착 방향이 반대라 회전 방향이 반대로 나올 수 있음 → 소프트웨어나 배선으로 맞춤

## 4. 센서 소켓 (Molex 5267-06)
| 핀 | J3 LIDAR_F (Rev C: Luna I2C, JP2 연결) | J4 TOF_L / J5 TOF_R (VL53L0X 또는 Luna I2C) |
|---|---|---|
| 1 | +5V | +5V |
| 2 | GND | GND |
| 3 | I2C_SCL (Luna pin3) | I2C_SCL |
| 4 | I2C_SDA (Luna pin2) | I2C_SDA |
| 5 | LIDAR_DRDY | TOFL_INT / TOFR_INT |
| 6 | LIDAR_MODE → JP2(열림=UART) | XSHUT_L / XSHUT_R + 1kΩ 풀다운(R3/R4) |
- I2C 풀업 R1/R2 4.7k → +3V3 (작년 작품은 풀업을 나중에 덧붙임)
- IMU U4 (GY-6500): 1 VCC(3.3V), 2 GND, 3 SCL, 4 SDA, 5 EDA(NC), 6 ECL(NC), 7 AD0(GND → 0x68), 8 INT, 9 NCS(3.3V), 10 FSYNC(GND)

## 4-1. 테스트·확장 헤더
- J10 TEST: 1 VBAT_SW, 2 +5V, 3 +3V3, 4 GND — 첫 전원 넣을 때 전압 확인용
- J11 EXPANSION: 1 +5V, 2 +3V3, 3 GND, 4 SCL, 5 SDA, 6 PA5(망고 J3.4) — 망고 헤더에서 남은 핀은 PA5 하나뿐

## 5. 검토 결과 (Rev B, 2026-11-10 추천안으로 확정)
| # | 항목 | 결정 |
|---|---|---|
| 1 | JP1 | 유지 + 실크 "USB 연결 시 JP1 제거" |
| 2 | 모터 커넥터 | Molex 5267-02 |
| 3 | 전원 스위치 | 3핀 슬라이드 2.54mm |
| 4 | 충전 모듈 | 판매 페이지 확인: BM 단자 없음 → 보드에 2핀 패드만, 모듈은 전선 연결. 뒷면 점퍼 **2S** 확인 |
| 5 | AMS1117 | 판매 페이지 확인: 한쪽 끝 VIN+/GND, 반대쪽 VOUT+/GND → 현재 핀 배정 맞음 |
| 6 | 수동부품 | 0805 |
| 7 | 역접속 보호 | Q1 AO3401A 추가, 퓨즈는 맨 앞 |
| 8 | 저전압 | 펌웨어에서 VBAT_ADC로 감시 (회로 변경 없음) |
| 9 | 여유 핀 | J11 확장 헤더 |

## 5-0. (이전) 임시 결정 기록
| # | 항목 | 임시 결정 | 확인할 것 |
|---|---|---|---|
| 1 | JP1 (3.3V → 망고) | 2핀 헤더 + 점퍼. 평소 연결 | 망고 USB와 동시 연결 시 두 레귤레이터 병렬 — 사용 규칙으로 할지, 다른 방식으로 할지 |
| 2 | 모터 커넥터 | Molex 5267-02 | 구입 목록에 없음 |
| 3 | 전원 스위치 | 3핀 슬라이드 (가운데 = 공통) | 구입 목록에 없음, 실물 핀 간격 |
| 4 | 충전 모듈 U5 | 2핀(B+, B−)만 연결 | **실물 핀 배치 / 셀 중간(BM) 단자 유무** — 있으면 BAT_MID에 연결 추가 |
| 5 | AMS1117 모듈 U2 | 1 VIN, 2 GND, 3 VOUT, 4 GND | **실물 실크 확인** (판매처마다 순서 다름) |
| 6 | 저항·세라믹 커패시터 크기 | 0805 | 손납땜 편의. 원하면 1206/0603 |
| 7 | 역접속 보호 | 없음 | 배터리를 거꾸로 넣으면 보호 안 됨 — 필요하면 P-MOSFET 추가 |
| 8 | 저전압 | — | 배터리가 약 6.5V 아래로 떨어지면 LM2596 출력 5V 유지 어려움 (TF-Luna 5V±0.1V 요구) |
| 9 | 여유 핀 | 없음 | 확장용 헤더(PA5, PC4 등)가 필요하면 추가 |

## 6. 다시 만들기
회로 수정은 `tools/design.js`(부품·연결 데이터)를 고친 뒤:
```
node tools/design.js                               # build.tcl, expected_nets.json 생성
node tools/cap.js source C:/ebs/09_CarBoard/tools/clear.tcl
node tools/cap.js source C:/ebs/09_CarBoard/tools/build.tcl
node tools/cap.js source C:/ebs/09_CarBoard/tools/save2.tcl
(pstswp.exe 넷리스트 → node tools/checknet.js 로 대조)
```
※ Capture에서 통신 서버(9020)가 켜져 있어야 함. 다 쓰면 Command Window에서 `::capCommServer::StopServer`로 끄기.

## 참고 출처
- GY-6500 핀: https://mischianti.org/tdk-invensense-mpu-6500-module-high-resolution-pinout-datasheet-schema-and-specs/ , https://easyelecmodule.com/an-article-to-master-mpu6500-6dof-gy-6500-sensor/
- AMS1117 모듈 핀 순서가 제품마다 다름: https://abra-electronics.com/voltage-regulator-modules/dc-dc-step-down-converters/mod-ams1117-3.3v.html

## 6. 모듈 내부 회로 분석 (수업 요구: "ToF·IMU는 인터페이스만 보지 말고 내부 회로까지")
판매처·커뮤니티 공개 회로도 기준. 실물 모듈의 부품 표기(레귤레이터 마킹 등)로 한 번 더 확인 권장.

| 모듈 | 내부 회로 | 이 보드 설계에 준 영향 |
|---|---|---|
| **GY-530 (VL53L0X)** | VIN → 2.8V LDO(보통 662K/XC6206 계열) → 센서. SDA/SCL은 2.8V 쪽 풀업(약 10k), **XSHUT은 2.8V 풀업**, GPIO1(INT)도 풀업. 센서 IO 최대 = AVDD(2.8V) 기준 | ① VIN에 +5V를 줘도 내부 LDO가 2.8V로 낮춤 → J4/J5 전원 5V로 통일 가능. ② 모듈 XSHUT 풀업 때문에 그대로 두면 **두 센서가 동시에 켜져 주소(0x29) 충돌** → R3/R4 **1k 풀다운**으로 기본 OFF, MCU가 한 개씩 켜서 주소 재지정. ③ 보드 I2C 풀업(R1/R2 4.7k → 3.3V)과 모듈 풀업이 병렬 → 실효 약 3.2k, 400kHz까지 문제없음 |
| **GY-6500 (MPU-6500)** | VCC → 3.3V LDO(662K) → 칩. SDA/SCL 풀업(약 10k), AD0 풀다운(주소 0x68), NCS 풀업(I2C 모드) | VCC에 +3V3을 주므로 LDO 드롭으로 칩 전압 약 3.1~3.2V (동작 범위 1.71~3.6V 이내). AD0=GND → 0x68, VL53L0X(0x29)·TF-Luna I2C(0x10)와 주소 겹치지 않음. INT → PB0(IMU_INT)로 데이터 준비 인터럽트 사용 가능 |
| **TF-Luna** | 5V 입력(평균 70mA, 최대 150mA), 신호 3.3V LVTTL. 6핀 1.25mm: 1 +5V, 2 RXD/SDA, 3 TXD/SCL, 4 GND, 5 CONFIG(GND=I2C, 개방=UART), 6 MUX(데이터 준비/스위칭 출력) | 정면 J3(Rev C): I2C 모드(JP2 연결), 공유 I2C1 버스. 6번 MUX → LIDAR_DRDY(PB1). 측면 소켓에 꽂으면 J4/J5 6번(1k 풀다운)이 CONFIG를 GND로 → **자동으로 I2C 모드**. 신호가 3.3V라 STM32와 직결 가능 |
| **TB6612FNG 모듈** | VM(모터, 최대 15V) / VCC(로직 2.7~5.5V), 채널당 평균 1.2A·순간 3.2A, 내부 과열 차단 | VM = 배터리 직결(교수님: 완충 직결이 빨라야 함), VCC = 3.3V로 MCU 로직과 동일. 한 채널에 모터 2개 병렬 → 장시간 정지(벽에 막힘) 시 과열 차단 가능 → 펌웨어에서 정지 감지 시 PWM 차단 권장 |
| **LM2596S 모듈 / AMS1117 모듈** | 스위칭 강압(최대 3A 실사용) / LDO(1A, 드롭 약 1.1V) | 8.4V→5V는 스위칭(발열 작음), 5V→3.3V는 LDO: 손실 (5−3.3)×I. 3.3V 부하(망고+IMU+로직) 약 150mA → 0.26W로 여유 |

## 7. 센서 고정 (v5 추가)
- 정면 TF-Luna: 보드 M3 구멍 (21, 42)·(21, 58) [mm, 앞쪽 x=0]. TF-Luna 고정 귀는 Ø2.2 ×2, 간격 30.5mm이고 **렌즈와 같은 수직면**에 있어 L자 브래킷(3D 프린트/알루미늄 앵글)에 M2로 고정 → 브래킷을 보드에 M3로 고정
- 좌측 ToF: (22, 14)·(30, 14), 우측 ToF: (19, 93)·(27, 93) — 세로로 세운 센서(4주차: 누운 센서는 측면을 못 봄)를 브래킷으로 고정
- 모든 구멍은 무도금 3.2mm, 주변 구리와 2mm 이상 떨어짐

## 8. LM2596S 모듈 확정: VLT-VC021 (2026-11-12, 수급 문제로 교수님 공지)
- 판매 페이지: https://www.devicemart.co.kr/goods/view?no=15959831 (Voltly LM2596S DC-DC 3A 강하형)
- 표준 43×21mm LM2596 모듈. 네 모서리 패드: 한쪽 끝 IN+ / IN−, 반대쪽 끝 OUT+ / OUT− → 보드 풋프린트 MOD_LM2596S_VC021(핀 격자 39.81 × 17.73mm, 1 IN+, 2 IN−, 3 OUT+, 4 OUT−)과 일치. 보드 실크 IN+/IN−/OUT+/OUT− 표시에 모듈 표기를 맞춰 장착
- 3A 정격: 5V 부하(센서 3개 최대 약 0.5A + 3.3V 쪽) 대비 충분
- **주의: 가변 출력 모듈(파란 트리머 W103)** → 출고 상태 출력 전압이 5V가 아님. 보드에 납땜하기 전에 단독으로 배터리(7~8.4V)를 연결하고 트리머를 돌려 **OUT = 5.0V**로 맞춘 뒤 장착. 맞추지 않고 꽂으면 5V 라인(TF-Luna, 센서, LED)에 배터리 전압이 걸릴 수 있음

## 9. Rev C (2026-11-15) — 11/12 수업 내용 반영
수업 노트(노션 'TF-Luna'): I2C는 센서·레지스터 주소 필요, STM32 마스터/Luna 슬레이브, 여러 개면 trigger 모드, 주소는 #define, 블루투스 모듈 허용, 점퍼선 대신 커넥터, Luna 위로 선 1cm 이하, 3D 프린트 장착 허용.

| 변경 | 내용 |
|---|---|
| 정면 TF-Luna → I2C | J3 3·4번을 I2C_SCL/SDA로. 세 소켓(J3/J4/J5) 핀 배치 동일 → 어느 소켓에 어떤 센서든 가능. JP2: TF-Luna면 **연결**(CONFIG=GND → I2C), 정면에 VL53L0X면 **개방**(XSHUT 모듈 풀업으로 켜짐) |
| 블루투스 J12 | 1x6 암헤더, HC-05/06 ZS-040 순서: 1 STATE(NC) 2 RXD←PB10 3 TXD→PB11 4 GND 5 VCC(5V) 6 EN(NC). 모듈을 소켓에 세워 꽂음(전선 없음). HC-05 신호는 3.3V라 STM32 직결 가능, 전류 약 40mA |

**펌웨어 메모**
- I2C1(PB6/PB7) 한 버스에: MPU6500 0x68, TF-Luna 기본 0x10, VL53L0X 0x29(부팅마다 재지정)
- 부팅 순서: XSHUT_L/R이 1k 풀다운으로 꺼진 상태 → (정면이 VL53이면 정면부터) 0x29를 새 주소로 바꾸고 → XSHUT_L 켜서 변경 → XSHUT_R 켜서 변경. 정면 Luna는 0x10 그대로
- TF-Luna 여러 개(작년식 Luna×3)면 같은 0x10이 겹치므로 **한 개씩 연결해 주소를 바꿔 저장**(Luna 설정 명령, 전원 꺼도 유지) 후 **trigger 모드**(프레임레이트 0 + 측정 명령)로 번갈아 측정 → 서로 빛 간섭 방지
- 주소·레지스터는 `#define`으로 정의 (예: `#define LUNA_ADDR_F 0x10`, `#define MPU_ADDR 0x68`)
- I2C 속도 400kHz 기본, 케이블이 길어 오류가 나면 100kHz
- 블루투스: USART3 9600bps(HC-05/06 기본), 주행 중 센서값 출력·PID 값 수정·원격 정지

**조립 메모**
- TF-Luna 기본 케이블(양쪽 1.25mm 암)을 필요한 길이만 남기고 잘라 5263 단자 + 5264-06 하우징으로 압착 → J3/J4/J5(5267, 극성 있음)에 꽂음
- 케이블이 Luna 위로 1cm 넘게 올라오지 않게 짧게 정리 (J3가 센서 바로 아래 앞쪽 끝에 있어 유리)
- Luna 브래킷은 3D 프린트 가능, 보드 M3 구멍 (21,42)(21,58) 사용
