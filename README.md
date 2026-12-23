<div align="center">

# STM32 자율주행 차량

**회로와 PCB부터 펌웨어까지 직접 만들어 복도 한 바퀴를 스스로 도는 차**

<img src="docs/images/car.jpg" width="620" alt="완성한 자율주행 차량">

![Lap](https://img.shields.io/badge/lap_time-2:58-257de0)
![Rank](https://img.shields.io/badge/rank-7_/_23-257de0)
![MCU](https://img.shields.io/badge/MCU-STM32F103-444)
![Language](https://img.shields.io/badge/C-no_HAL-444)
![PCB](https://img.shields.io/badge/PCB-Allegro_22.1-444)

</div>

| 🏁 최종 기록 | 🏆 순위 | ⚡ 첫 완주보다 | 🛡️ 대회 주행 |
|:---:|:---:|:---:|:---:|
| **2분 58초** | **23명 중 7등** | **42초 단축** | **충돌 없이 완주** |

경북대학교 임베디드시스템설계(2026년 2학기) 프로젝트입니다. 건물 2층 복도 한 바퀴를 벽에 부딪히지 않고 빠르게 도는 것이 목표였고, 모터, 배터리, 바퀴는 모두 같은 부품을 썼습니다.

## 어떻게 달리나

```mermaid
flowchart LR
    A["ToF 센서 3개<br/>정면 · 왼쪽 · 오른쪽"] --> C["STM32F103<br/>주행 제어"]
    B["자이로<br/>MPU6500"] --> C
    C --> D["모터 드라이버<br/>TB6612"] --> E["모터 4개"]
    C <--> F["블루투스<br/>기록 · 명령"] <--> G["노트북 앱"]
```

1. **직선**: 양옆 벽까지의 거리로 목표 방향을 정하고, 자이로로 그 방향을 유지합니다.
2. **코너 찾기**: 달린 거리로 "이쯤이면 코너"인 구간을 정해 두고, 그 안에서만 코너를 찾습니다. 문이나 기둥을 코너로 착각하지 않기 위해서입니다.
3. **두 번 꺾기**: 먼저 정해진 각도로 한 번 꺾고 직진합니다. 벽이 가까워지면 한 번 더 꺾어 90°를 맞춥니다.
4. **거리 보정**: 엔코더가 없어서 모터 명령과 배터리 전압으로 거리를 추정하고, 길이를 아는 첫 구간에서 오차를 보정합니다.

<img src="docs/images/track_map.svg" width="760" alt="주행 기록으로 그린 복도 한 바퀴 지도">

<sub>엔코더 없이 추정한 경로라 출발점과 도착점이 조금 어긋나 보입니다.</sub>

## 3분 40초에서 2분 58초까지

<img src="docs/images/lap_times.svg" width="760" alt="날짜별 랩타임 막대그래프">

| 문제 | 찾은 원인 | 해결 |
|---|---|---|
| 자이로 읽기 67% 실패 | 다른 센서(TF-Luna)가 UART 모드로 켜져 I2C 클럭 선을 막음 | 모드 점퍼를 연결해 실패율 0% |
| 같은 코드인데 3:40에서 3:57로 느려짐 | 앞바퀴 하나가 끌림. 좌우 모터 명령 차이로 발견 | 바퀴 수리로 3:57 → 3:20 |
| 첫 코너에서 휘청거림 | 경로 추종과 벽 보정이 번갈아 걸림 | "두 번 꺾기"로 단순화 |
| 4번째 코너 앞 의자 | 거리를 짧게 세어 늦게 꺾음 | 벽이 끝난 뒤 1.3 m에서 꺾도록 변경 |

문제마다 가설을 세우고 확인한 과정은 [문제 해결 기록](docs/troubleshooting.md)에 있습니다.

## 시뮬레이션으로 먼저 부딪혀 보기

실제 주행 기록으로 복도 지도를 만들고, 그 위에서 **차에 들어가는 제어 코드(`control.c`)를 그대로** 돌렸습니다. 속도, 바퀴 힘, 센서 끊김, 출발 위치를 무작위로 바꿔 가며 실패한 경우만 골라 고쳤습니다.

| 실제보다 나쁜 조건에서 400번 주행 | 고치기 전 충돌 | 고친 뒤 충돌 |
|---|:---:|:---:|
| 왼쪽 코스 (대회 코스) | 11 | **0** |
| 오른쪽 코스 | 13 | **4** |

## 하드웨어

<img src="docs/images/car_board_render.png" width="760" alt="직접 설계한 차량 보드">

| 구분 | 부품 |
|---|---|
| MCU | Mango M32 (STM32F103RBT6, 72 MHz) |
| 차량 보드 | 직접 설계한 Rev C, 2층 |
| 거리 센서 | TF-Luna 3개 (I2C `0x10` 정면, `0x11` 왼쪽, `0x12` 오른쪽) |
| 자이로 | MPU6500 |
| 구동 | TB6612FNG 1개, TT 모터 4개 |
| 전원 | 18650 2개 직렬, 5 V와 3.3 V 변환, 역전압 보호 |
| 센서 받침 | 3D 프린트 데크 |

## 폴더 구성

| 폴더 | 내용 |
|---|---|
| [`firmware/`](firmware) | 차량 펌웨어, 구워서 쓰는 `bin/car.bin`, PC 시뮬레이터(`test/`) |
| [`pc_tools/`](pc_tools) | 블루투스 조종 및 기록 앱, 그래프 도구, 실제 주행 기록(`logs/`) |
| [`hardware/`](hardware) | 차량 보드와 STM32 보드의 회로도, PCB, 거버 |
| [`mechanical/`](mechanical) | 3D 프린트 부품(STL)과 생성 스크립트 |
| [`docs/`](docs) | [문제 해결](docs/troubleshooting.md), [회로 설명](docs/circuit_notes.md), [설계 결정](docs/design_decisions.md), [조립 방법](docs/assembly_guide.md) |

## 직접 돌려 보기

**펌웨어 빌드** (Arm GNU Toolchain 필요)

```bash
cd firmware
make            # build/car.bin 생성
```

**굽기**: 빨간 스위치를 1로 두고 RESET을 누른 뒤 실행합니다. 끝나면 스위치를 0으로 돌리고 RESET을 누릅니다.

```bash
STM32_Programmer_CLI -c port=COM3 br=115200 -w bin/car.bin 0x08000000 -v
```

**PC에서 왼쪽 코스 시뮬레이션** (gcc 필요)

```bash
cd firmware
gcc -O2 -Iinc test/simreal.c src/control.c -lm -o test/simreal.exe
./test/simreal.exe test/world_2f_1054.txt 1000 trackp=0.3
```

**노트북 앱** (Python 3, 추가 설치 없음)

```bash
cd pc_tools
python drive.py
```

**출발**: 출발점에 차를 놓고 RESET을 누릅니다. `USER` 버튼은 왼쪽 코스, `WKUP` 버튼은 오른쪽 코스입니다. 출발 전 자이로를 보정하는 동안에는 차를 움직이지 않아야 합니다.
