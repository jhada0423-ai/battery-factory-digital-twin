# Battery Factory Digital Twin — 폐배터리 자동 분해·재공정 시뮬레이션

> Isaac Sim 디지털 트윈 환경에서 M0609 협동로봇 다수가 컨베이어로 투입된 폐배터리를 나사 분해, 뚜껑 개방, 셀 추출·검사, 정상 셀 재조립까지 순차 처리하는 배터리 재제조 자동화 시스템 (5인 팀 프로젝트, 2026.07.30~2026.08.12)

![System Architecture](D-2_system_architecture.png)

## Key Features

- **다중 M0609 로봇 오케스트레이션**: VG10 흡착 그리퍼, RG2 그리퍼, 스크류드라이버 엔드이펙터를 각각 장착한 M0609 로봇들이 std_srvs/Trigger 서비스 체인으로 하나의 공정을 순차 수행
- **나사 분해·재조립**: 상태머신(HOME_ALIGN→MOVE_WAYPOINT→APPROACH→STABILIZE→SCREW→RETRACT) 기반으로 배터리 케이스 나사를 분해/체결
- **셀 추출 및 이중 판정 분류**: RG2 그리퍼로 셀을 추출해 전압 검사와 CNN 외형 검사를 모두 통과한 셀만 새 케이스에 재적재
- **읽기 전용 실시간 모니터링 UI**: `/rosout` 로그를 구독해 공정 단계·검사 결과를 웹에서 시각화 (로봇 제어에는 관여하지 않음)

## System Architecture

빨간색 박스가 본인이 직접 구현한 나사 분해·재체결 FSM과 셀 판정 로직(`GripCellNode`), 파란색 박스가 팀이 함께 구현한 이송·커버·CNN·UI 파트다. (팀이 발표 때 그린 원본 다이어그램은 `D-2_system_architecture.png`/`D-2_flowchart.png`로 남겨뒀고, 아래 다이어그램은 그 구조를 실제 코드 기준으로 다시 그린 것이다 — 원본에는 "CNN 검사 planned"로 표시돼 있었지만 실제로는 구현·연동까지 완료된 상태라 그 부분을 바로잡았다.)

```mermaid
%%{init: {'theme': 'base', 'themeVariables': {'background': '#ffffff', 'fontFamily': 'Apple SD Gothic Neo, Malgun Gothic, sans-serif', 'fontSize': '14px', 'primaryTextColor': '#1a1a1a', 'lineColor': '#555555'}, 'flowchart': {'curve': 'basis', 'htmlLabels': true}}}%%
flowchart LR
    classDef own fill:#FDECEC,stroke:#C24343,stroke-width:1.6px,color:#611E1E,rx:8,ry:8;
    classDef team fill:#EAF2FB,stroke:#3B6EA5,stroke-width:1.2px,color:#12314F,rx:8,ry:8;
    classDef infra fill:#F1F1F1,stroke:#5A5A5A,stroke-width:1.2px,color:#2B2B2B,rx:8,ry:8;

    subgraph SIM[" 🖥️  main.py · Isaac Sim / ROS2 단일 프로세스 "]
        direction TB
        ORCH["🧩 BatteryFactoryTask + 오케스트레이션<br/>rclpy.spin_once() · world.step()<br/>(본인이 9개 노드를 서비스체인으로 통합)"]:::own

        subgraph TRANSPORT[" 이송 (팀 협업) "]
            direction LR
            VGP["VG10PalletNode"]:::team
            VGW["VG10WorktableNode"]:::team
            VGO["VG10OutfeedNode<br/>(TODO)"]:::team
        end

        subgraph DISASSEMBLE[" 분해·검수 (본인 직접 구현) "]
            direction LR
            SCREW1["ScrewDisassemblyNode<br/>나사 분해 FSM"]:::own
            COVER1["BatteryCoverDropNode"]:::team
            GRIP["GripCellNode<br/>셀 추출 · 전압/CNN 판정"]:::own
        end

        subgraph REASSEMBLE[" 재조립 (팀 협업) "]
            direction LR
            COVER2["SuctionCoverCloseNode"]:::team
            SCREW2["ScrewTighteningNode<br/>나사 재체결 FSM"]:::own
            OUTFEED["CaseOutfeedNode"]:::team
        end
    end

    CNN["🧠 CNN 외관 검사 노드<br/>cell_inspection_node.py<br/>(별도 프로세스, ResNet-34)"]:::team
    RUNTIME["🦾 M0609 + VG10/RG2<br/>RMPFlow · USD Stage/PhysX"]:::infra
    UI["📊 Web UI (읽기 전용)<br/>/rosout 구독 · Three.js"]:::team

    ORCH --> VGP --> VGW --> SCREW1 --> COVER1 --> GRIP
    GRIP -->|"/inspect_cell (Trigger)"| CNN
    GRIP --> COVER2 --> SCREW2 --> OUTFEED
    ORCH -.->|"공유"| RUNTIME
    ORCH -.->|"/rosout 로그"| UI
```

## 동작 플로우

### A. 배터리 팩 처리 전체 흐름

```mermaid
%%{init: {'theme': 'base', 'themeVariables': {'background': '#ffffff', 'primaryColor': '#ffffff', 'primaryBorderColor': '#000000', 'primaryTextColor': '#000000', 'lineColor': '#000000', 'edgeLabelBackground':'#ffffff'}, 'flowchart': {'curve': 'linear'}}}%%
flowchart TD
    classDef proc fill:#ffffff,stroke:#000000,stroke-width:1.4px,color:#000000;
    classDef term fill:#000000,stroke:#000000,stroke-width:1.4px,color:#ffffff;
    classDef own fill:#f2f2f2,stroke:#000000,stroke-width:1.4px,color:#000000;

    START(["배터리 팩 파레트 대기"]):::term
    P1["① VG10PalletNode<br/>파레트 → 컨베이어<br/>/vg10_pallet/run_pallet_to_conveyor"]:::proc
    P2["② 컨베이어 게이트 감지<br/>bbox 겹침 시 16초 정지"]:::proc
    P3["③ VG10WorktableNode<br/>컨베이어 → 작업대<br/>/vg10_worktable/run_pick_place"]:::proc
    P4["④ ScrewDisassemblyNode<br/>나사 4개 분해 FSM<br/>/start_screw_process"]:::own
    P5["⑤ BatteryCoverDropNode<br/>커버·구케이스 분리·폐기<br/>/start_battery_cover_drop"]:::proc
    P6["⑥ GripCellNode<br/>셀 4개 추출·검사·분류<br/>(상세 · 플로우 B)"]:::own
    P7["⑦ 빈 구케이스 폐기<br/>+ 예비 케이스 교체"]:::own
    P8["⑧ SuctionCoverCloseNode<br/>새 커버 장착<br/>/suction_cover_close"]:::proc
    P9["⑨ ScrewTighteningNode<br/>나사 4개 재체결 FSM<br/>/start_screw_tightening"]:::own
    P10["⑩ CaseOutfeedNode<br/>완성 팩 반출"]:::proc
    END(["다음 배터리 대기"]):::term

    START --> P1 --> P2 --> P3 --> P4 --> P5 --> P6 --> P7 --> P8 --> P9 --> P10 --> END
```

### B. 셀 단위 검사·분류 상세 (본인 구현 핵심 로직)

전압 측정과 CNN 외형 검사를 모두 통과해야 새 케이스에 적재되고, 하나라도 실패하면 바닥으로 폐기된다.

```mermaid
%%{init: {'theme': 'base', 'themeVariables': {'background': '#ffffff', 'primaryColor': '#ffffff', 'primaryBorderColor': '#000000', 'primaryTextColor': '#000000', 'lineColor': '#000000', 'edgeLabelBackground':'#ffffff'}, 'flowchart': {'curve': 'linear'}}}%%
flowchart TD
    classDef proc fill:#ffffff,stroke:#000000,stroke-width:1.4px,color:#000000;
    classDef dec fill:#ffffff,stroke:#000000,stroke-width:1.4px,color:#000000;
    classDef term fill:#000000,stroke:#000000,stroke-width:1.4px,color:#ffffff;
    classDef own fill:#f2f2f2,stroke:#000000,stroke-width:1.4px,color:#000000;

    IN(["GripCellNode 진입<br/>cell_1 .. cell_4 반복"]):::term
    PICK["① RG2로 셀 픽업<br/>FixedJoint 해제"]:::own
    MOVE["② 고정 검사 위치로 이동<br/>+ 카메라 확보를 위해 150mm 상승"]:::own
    VOLT["③ 전압 측정<br/>sample_voltage() (동일 프로세스 직접 호출)"]:::own
    VOLTOK{"voltage_ok = 전압 ≥ 9.0V"}:::dec
    CNNCALL["④ CNN 검사 요청<br/>/inspect_cell (Trigger) 호출<br/>→ cell_inspection_node.py"]:::own
    CNNDETAIL["ResNet-34로 top/side 이미지 추론<br/>top≥0.50 AND side≥0.027 → cnn_ok"]:::proc
    FINAL{"final_ok = voltage_ok AND cnn_ok<br/>(CNN 응답 없으면 voltage_ok로 대체)"}:::dec
    REGRIP["⑤ 셀 재파지"]:::own
    PASS["⑥-A PASS<br/>새 케이스의 빈 슬롯에 배치<br/>stack_count += 1"]:::own
    FULLCHK{"stack_count > 4 ?"}:::dec
    SWAP["/suction_cover_close 발행<br/>+ 예비 케이스로 교체"]:::proc
    FAIL["⑥-B FAIL<br/>100mm 들어올린 뒤<br/>joint_1 -90° 회전"]:::own
    DROP["바닥으로 낙하 애니메이션<br/>(72-step 보간)"]:::own
    NEXT{"N < 4 ?"}:::dec
    DISCARD["빈 구케이스 폐기<br/>(4개 처리 후, 성공/실패 무관)"]:::own
    OUT(["다음 배터리 / 완료"]):::term

    IN --> PICK --> MOVE --> VOLT --> VOLTOK
    VOLTOK --> CNNCALL --> CNNDETAIL --> FINAL
    FINAL -- 예 --> REGRIP --> PASS --> FULLCHK
    FULLCHK -- 예 --> SWAP --> NEXT
    FULLCHK -- 아니오 --> NEXT
    FINAL -- 아니오 --> REGRIP2["⑤ 셀 재파지"]:::own --> FAIL --> DROP --> NEXT
    NEXT -- 예 --> PICK
    NEXT -- 아니오 --> DISCARD --> OUT
```

> 참고: 발표 문서(`docs/TECHNICAL_NOTES.md`)에는 전압 기준이 11.0V로 적혀 있지만, 실제 `main.py`에서 `GripCellNode`를 생성할 때 넘기는 값은 9.0V다. 코드 기준(실제 동작 기준)으로 다이어그램을 그렸다.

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
