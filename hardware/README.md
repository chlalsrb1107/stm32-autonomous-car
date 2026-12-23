# 하드웨어

| 폴더 | 내용 |
|---|---|
| `car_board/` | 차량 보드 Rev C. 회로도(OrCAD Capture), 넷리스트, 보드(Allegro 22.1), 풋프린트, 거버와 드릴 |
| `car_board/scripts/` | 회로도, 풋프린트, 배치를 스크립트로 다시 만드는 코드. 작업 PC의 경로(`C:/ebs/...`)가 들어 있어 쓰려면 경로를 바꿔야 합니다 |
| `mcu_board/` | 직접 설계한 STM32F103 보드 Rev2 (60 × 30 mm, 2층). 차량에는 같은 핀 순서의 상용 Mango M32를 올렸습니다 |

![STM32 보드 윗면](../docs/images/mcu_board_top.png)

STM32 보드 회로도는 2026-10-17판이고, 보드와 거버는 그 뒤 수정한 Rev2입니다.
