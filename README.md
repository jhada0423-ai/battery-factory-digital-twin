# Battery Factory Digital Twin — 폐배터리 자동 분해·재공정 시뮬레이션

> Isaac Sim 디지털 트윈 환경에서 M0609 협동로봇 다수가 컨베이어로 투입된 폐배터리를 나사 분해, 뚜껑 개방, 셀 추출·검사, 정상 셀 재조립까지 순차 처리하는 배터리 재제조 자동화 시스템 (5인 팀 프로젝트, 2026.07.30~2026.08.12)

![System Architecture](D-2_system_architecture.png)

## Key Features

- **다중 M0609 로봇 오케스트레이션**: VG10 흡착 그리퍼, RG2 그리퍼, 스크류드라이버 엔드이펙터를 각각 장착한 M0609 로봇들이 std_srvs/Trigger 서비스 체인으로 하나의 공정을 순차 수행
- **나사 분해·재조립**: 상태머신(HOME_ALIGN→MOVE_WAYPOINT→APPROACH→STABILIZE→SCREW→RETRACT) 기반으로 배터리 케이스 나사를 분해/체결
- **셀 추출 및 이중 판정 분류**: RG2 그리퍼로 셀을 추출해 전압 검사와 CNN 외형 검사를 모두 통과한 셀만 새 케이스에 재적재
- **읽기 전용 실시간 모니터링 UI**: `/rosout` 로그를 구독해 공정 단계·검사 결과를 웹에서 시각화 (로봇 제어에는 관여하지 않음)

## System Architecture

전체 흐름은 아래와 같다 (상세 다이어그램은 `D-2_flowchart.png` 참고).

```
Pallet → Worktable → Unscrew → Cover Drop → [Cell Inspection ×4] → Cover Close → Screw Tightening → Completed Pack
                                                  ├─ Voltage ≥ 11.0V?
                                                  └─ CNN 외형 검사 통과?
                                              둘 다 PASS → new_case 적재 / 하나라도 FAIL → discard
```

## Tech Stack

| 구분 | 내용 |
|---|---|
| 언어 | Python |
| 시뮬레이터 | NVIDIA Isaac Sim (USD / PhysX / RMPFlow) |
| 로봇 미들웨어 | ROS2 Humble (rclpy, std_srvs) |
| 로봇 | Doosan M0609 × 다수 |
| 엔드이펙터 | OnRobot VG10(흡착), OnRobot RG2(그리퍼), Screwdriver |
| AI 검사 | PyTorch, torchvision (CNN 외형 검사) |
| 모니터링 | Flask, `/rosout` 구독 |

## 담당 파트

본 저장소는 5인 팀 프로젝트의 결과물이며, 팀 전체 파이프라인을 온전히 이해할 수 있도록 전체 코드를 공개한다.

- **본인 직접 구현**
  - `src/rokey_d2_gamin_4/controller/screw_disassembly_node.py`, `screw_tightening_node.py` — 나사 분해·체결 상태머신
  - `src/rokey_d2_gamin_4/controller/grip_cell_node.py` — RG2 셀 추출 + 전압/CNN 이중 판정 분류
  - `src/rokey_d2_gamin_4/main.py` 통합 오케스트레이션 — AI 페어 프로그래밍으로 나사 분해→뚜껑 개방→셀 추출 서비스 트리거 체인을 설계하고 9개 노드를 단일 프로세스로 통합 (상세 배경: `src/rokey_d2_gamin_4/docs/INTEGRATION_NOTES.md`)
- **팀 협업 파트**
  - VG10 이송 (`vg10_pallet_node.py`, `vg10_worktable_node.py`, `vg10_outfeed_node.py`, `vg10_suction_pick_place_controller.py`)
  - 뚜껑 개방/폐쇄 (`battery_cover_drop_node.py`, `suction_cover_close_node.py`)
  - CNN 외형 검사 (`src/cnn/cell_inspection_node.py`)
  - 웹 모니터링 UI (`src/ui/`)

## 실행 방법

상세 실행 순서·의존성·ROS2 인터페이스는 [`docs/TECHNICAL_NOTES.md`](docs/TECHNICAL_NOTES.md)를 참고한다.

```bash
# 1. CNN 검사 노드
./scripts/run_cnn_inspection.sh

# 2. Isaac Sim 메인 시뮬레이션
export ISAAC_SIM_PYTHON=/path/to/isaacsim/python.sh
./scripts/run_main_isaac.sh

# 3. 공정 모니터링 UI (읽기 전용)
./src/ui/run_ui.sh 8107
```

## 참고

Isaac Sim 씬(USD)·학습된 CNN 가중치(.pt) 등 대용량 시뮬레이션 에셋은 저장소 용량 문제로 포함하지 않았다. 실행에 필요한 전체 Python 소스·ROS2 연동 코드·설정 파일은 모두 포함되어 있다.
