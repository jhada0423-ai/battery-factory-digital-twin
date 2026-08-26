# rokey_d2_gamin_4 — 나사 분해/체결 · 셀 이중 판정 · 공정 오케스트레이션

이 폴더는 5인 팀 프로젝트의 통합 실행 패키지(`main.py` + `controller/`)다. 폴더 전체를 팀원과 공유하지만, 이 문서는 그중 **본인이 직접 구현한 세 부분**만 다룬다.

- `controller/screw_disassembly_node.py`, `controller/screw_tightening_node.py` — 나사 분해·체결 상태머신
- `controller/grip_cell_node.py` — RG2 셀 추출 + 전압/CNN 이중 판정 분류
- `main.py` — 9개 ROS2 노드를 `std_srvs/Trigger` 체인으로 엮는 통합 오케스트레이션

같은 폴더의 다른 컨트롤러(`vg10_worktable_node.py`, `vg10_pallet_node.py`, `vg10_outfeed_node.py`, `battery_cover_drop_node.py`, `suction_cover_close_node.py`, `vg10_suction_pick_place_controller.py`)와 `src/cnn/`, `src/ui/`는 팀원 구현이며 이 문서에서는 통합 지점(서비스 이름·입출력)만 언급한다. 팀 전체 그림·담당 파트 표는 저장소 최상위 [`README.md`](../../README.md)를 참고한다.

## 1. 나사 분해·체결 — `screw_disassembly_node.py` / `screw_tightening_node.py`

두 파일은 **동일한 7단계 상태머신**을 공유한다(로그 문자열 기준: `HOME_ALIGN → MOVE_WAYPOINT → APPROACH → STABILIZE → SCREW → RETRACT → RETURN_HOME`). 분해는 배터리 케이스(`good_battery_*`)의 나사 4개(`nasa_1~4`)를 대상으로, 체결은 새 케이스(`new_battery_0N`)가 4개 셀로 가득 찬 뒤 같은 로봇(`M0609_SCREW`, 드라이버 공구 고정 장착)으로 나사를 다시 조인다. 회전 방향만 부호로 갈린다(`SCREW_ROTATE_INCREMENT`: 분해 `+0.6 rad/step`, 체결 `-0.6 rad/step`).

```text
[Trigger] /start_screw_process 또는 /start_screw_tightening
   │
   ▼
HOME_ALIGN        관절 공간 보간으로 HOME 자세 진입 (HOME_STEPS 프레임)
   │
   ▼
MOVE_WAYPOINT      나사 상공(LIFT_HEIGHT=0.25m)으로 XY 정렬 (RMPFlow, 10프레임마다 재관측)
   │  (3번째 나사는 이전 나사와의 중간 상공 경유점을 한 번 더 거침 — 긴 횡이동 완화)
   ▼
APPROACH           나사 머리까지 실제 접근 (SCREW_WORK_CLEARANCE=0.045m)
   │
   ▼
STABILIZE          정지 후 STABILIZE_STEPS(=10) 프레임 대기
   │
   ▼
SCREW               드라이버 tip 애니메이션 회전(rotate_step) + SCREW_STEPS(=40) 프레임 유지
   │
   ▼
RETRACT             LIFT_HEIGHT만큼 후퇴, 다음 나사 인덱스로 → MOVE_WAYPOINT 반복 (4개 완료 시 RETURN_HOME)
   │
   ▼
RETURN_HOME         HOME 자세로 복귀 후 서비스 응답
```

각 단계는 `main.py`가 이미 만든 `world`/`robot`을 **직접** 돌리는 블로킹 while 루프다(`self._world.step(render=True)`를 반복). 별도 `SimulationApp`/`World`를 새로 만들지 않는다 — 원래 `screw_disassembly/run_screw_disassembly.py` + `ros_bridge_node.py`가 독립 프로세스 2개(파일 폴링으로 트리거)였던 것을, `main.py`의 World 안에서 도는 서비스 노드 하나로 통합한 것이다(원본 스크립트는 참고용으로 그대로 둠).

### 오프셋/허용오차 상수 (두 파일 공통 origin)

```python
SCREW_HEAD_Z_OFFSET      = 0.010   # 나사 머리 bbox 최댓값 위 여유
SCREW_WORK_CLEARANCE     = 0.045   # 접근 시 나사 머리와의 이격 거리
RMP_POSITION_TOLERANCE   = 0.045   # APPROACH 도달 판정 반경
RMP_HORIZONTAL_TOLERANCE = 0.015   # MOVE_WAYPOINT XY 정렬 판정 반경
RETRACT_POSITION_TOLERANCE = 0.050
LIFT_HEIGHT               = 0.25   # 나사 상공 대기 높이
SCREW_HOVER_Z_OFFSETS = [-0.005, 0.0, 0.0, -0.005]   # 나사별 상공 Z 미세보정
SCREW_WORK_Z_OFFSETS  = [-0.003, 0.0, 0.0, -0.003]   # 나사별 작업 Z 미세보정
GLOBAL_TARGET_Z_OFFSET   = -0.001
```

이 값들은 **`screw_disassembly/run_screw_disassembly.py`(별도 씬 `factory_work_set_screw.usd`, 배터리가 고정틀에 정확히 고정된 상태)에서 튜닝된 값을 그대로 옮긴 것**이다(`screw_disassembly_node.py:13-17` 주석). `main.py` 통합 씬에서는 작업대 로봇이 흡착으로 내려놓은 배터리라 위치/자세 오차가 더 커서, 실기 워크벤치 공차에 맞춰 4개 나사 각각의 hover/work Z 오프셋(`SCREW_HOVER_Z_OFFSETS`, `SCREW_WORK_Z_OFFSETS`)을 나사별로 따로 재조정해 둔 것이 이 상태머신의 실질적 튜닝 포인트다. 나사 위치 자체는 고정 좌표가 아니라 매번 `_observe_screw_position()`이 나사 prim의 **월드 bbox**를 관측해 계산한다 — 4개 나사가 USD 저작 시 동일 xform translate를 공유하지만(복사 배치) 실제 메시는 각자 다른 위치에 있어서, xform pivot이 아니라 bbox 기준으로 구분한다.

체결(`screw_tightening_node.py`)에는 분해에 없는 추가 튜닝이 두 가지 있다.

- **`HOME_JOINT_POSITIONS = [0.52, -0.785, 1.57, 0.0, 1.57, 0.0]`** — joint_1을 분해용 HOME(`0.0`)에서 `+0.52 rad(≈30°)` 틀었다. 스크류 베이스와 작업대 방향(≈91°) vs 새 케이스(`new_battery_01`) 방향(≈121°)이 약 30° 어긋나 있어서, HOME_ALIGN/RETURN_HOME 때마다 작업대 쪽을 봤다가 다시 트는 낭비를 없애려는 조정이다. 코드 주석에 **"실측 아님, 실행하면서 조정 필요"**라고 명시돼 있다(`screw_tightening_node.py:33-39`).
- **`JOINT_LIMITS_DEG = {"joint_2": (0.0, 60.0)}`** — RMPFlow가 joint_2를 이 범위 밖으로 못 나가게, URDF 사본(`_generated_screw_tightening_m0609.urdf`)에 `<limit>`을 직접 구워 넣고 YAML의 `cspace_target_rmp` 게인을 0으로 꺼서 `joint_limit_rmp`(한계 회피)만으로 해를 찾게 한다(`_prepare_limited_config`). 사후에 액션의 joint_2만 clip하는 방식은 "RMPFlow가 6개 관절을 한꺼번에 묶어 푸는 해 중 하나만 나중에 바꾸면 나머지와 모순돼 영원히 수렴하지 못한다"는 걸 실제로 겪고(같은 목표 재시도만 하다 타임아웃) 바꾼 결과라고 주석에 남겨 뒀다(`screw_tightening_node.py:65-79`). `grip_cell_node.py`의 `IntegratedRmpRunner._prepare_limited_config`도 같은 기법을 쓴다.

체결 완료 후에는 `_freeze_completed_pack()`이 `casebase/casecover/nasa_1~4`를 kinematic으로 고정하고 `AssemblyJoints`(`casecover_to_casebase`, `nasa_1~4_to_casecover`)를 전부 비활성화해 완성 팩을 하나의 정적 조립체로 동결한 뒤, `VG10 출고(CaseOutfeedNode)`를 호출한다.

## 2. 셀 추출 + 전압/CNN 이중 판정 — `grip_cell_node.py`

`GripCellNode`는 RG2로 배터리(`good_battery_*`) 셀 4개를 하나씩 뽑아 검사대 좌표로 옮기고, **전압 검사와 CNN 외형 검사를 모두 통과한 셀만** 새 케이스(`new_battery_0N`)의 다음 빈 슬롯에 적재한다. `main.py` 안의 `_run_process()` 한 번의 서비스 호출 안에서 `world.step()`을 반복하는 긴 블로킹 함수로 구현돼 있다(자체 ROS 서비스를 기다리면 같은 프로세스의 `spin_once`가 안 돌아 교착되므로, 전압은 콜백 직접 호출로 우회 — 아래 참고).

### 셀 1개당 처리 흐름

```text
cell_count(1..4) 순회
   │
① RG2 픽업       gap-entry → side-insertion 접근, 손가락 접촉 시 GRIPPER_CLOSED로 재파지
   │              (cell_1만 CELL_PICK_X_CORRECTION_M={1: 0.003}로 +3mm 보정)
   ▼
② 검사 위치 이동  INSPECTION_CELL_CENTER_WORLD 고정 좌표로 이동, 카메라 확보 위해 150mm 상승
   ▼
③ 전압 판정       voltage = sample_voltage()  (동일 프로세스 직접 호출)
                  voltage_ok = voltage >= voltage_threshold   # main.py에서 9.0 주입
   ▼
④ CNN 판정        /inspect_cell (Trigger) → cell_inspection_node.py (팀원 구현, ResNet-34)
                  cnn_ok, cnn_message = 응답 파싱  (서비스 미가동 시 cnn_ok=None → voltage_ok로 대체)
   ▼
⑤ 최종 판정       inspection_ok = voltage_ok AND cnn_ok   ← 이중 판정
   │
   ├─ PASS ──▶ 재파지 → new_case 다음 빈 슬롯(stack_count)에 배치 → stack_count += 1
   │              stack_count > 4 이면(=4개 다 참) → 뚜껑 닫기 체인 발동 (§3)
   │
   └─ FAIL ──▶ 재파지 → 검사대 위 100mm 상승 → joint_1을 REJECT_JOINT1_OFFSET_RAD(-90°) 회전
                  → 공장 바닥(FACTORY_FLOOR_Z_M)으로 릴리스(폐기)
```

`cell_count`는 검사한 원본 셀 번호(1→5), `stack_count`는 new_case의 다음 적재 슬롯 번호(정상 판정 때만 증가)다. 이 둘을 분리해 둔 이유는 주석에 명시돼 있다 — "불량 셀은 stack_count를 증가시키지 않으므로 빈 슬롯이 생기지 않는다"(`grip_cell_node.py:19-21`). 예를 들어 cell_2가 불량이면 cell_count는 3으로 가지만 stack_count는 그대로라서, cell_3 정상품이 비어 있는 다음 슬롯을 채운다.

### 전압 임계값 — 11.0V(문서) → 9.0V(실제 코드)로 재조정한 지점

`grip_cell_node.py` 모듈 docstring(17행)에는 판정 임계값을 "`BatteryVoltageServer.MEAN_VOLTAGE=11.0V` 참고"라고 적어 뒀고, `docs/INTEGRATION_NOTES.md`(패치 설계 당시 문서, 42~49행)에도 `threshold = MEAN_VOLTAGE = 11.0 V`로 명시돼 있다. 하지만 실제로 `main.py`가 `GripCellNode`를 생성하는 지점(`main.py:2450`)은 다음과 같다.

```python
grip_cell_node = GripCellNode(
    ...
    voltage_threshold=9.0,
    ...
)
```

`voltage_ok = voltage >= self._voltage_threshold` (`grip_cell_node.py:2943`) 판정 자체는 그대로이고, **주입되는 숫자만 11.0 → 9.0으로 낮췄다.** 시뮬레이션의 전압 샘플링(`sample_voltage()`)이 실측 센서가 아니라 난수 기반 생성 분포라 값이 예상보다 낮게 자주 나왔고, 11.0V 기준으로는 정상 셀까지 "비정상"으로 과다 판정되는 문제가 있어 통과율을 높이려 튜닝한 값이다(문서와 코드가 어긋난 지점을 실제 실행 기준값으로 통일해 최상위 README에도 이미 각주로 남겨 뒀다). 이 폴더의 README는 **코드 값(9.0V)이 현재 동작 기준값**이라는 점을 다시 한번 명확히 한다 — 문서(11.0V)를 신뢰하지 말 것.

### 정상 4개 적재 완료 → 뚜껑 닫기·재조립 체인

새 케이스가 4개로 가득 차면(`stack_count > 4`) `_finish_full_destination()`이 로봇을 초기 Home으로 복귀시키고 `/suction_cover_close`를 호출한 뒤, 예비 케이스(`SPARE_CASE_NAMES = new_battery_02~04`)로 활성 목적지를 바꿔 다음 배터리를 이어서 채울 수 있게 한다. 이 뒤로는 팀원 구현 체인이 이어받는다 — §3에서 전체 그림을 정리한다.

### 그 밖의 실측 상수

```python
INSPECTION_CELL_CENTER_WORLD = [1.76465, 6.81899, 1.05231]   # 검사대 고정 world 좌표
INSPECTION_TCP_WORLD         = [1.76465, 6.81399, 1.06231]
REJECT_JOINT1_OFFSET_RAD = deg2rad(-90.0)   # 불량 폐기 시 joint_1 회전량
REJECT_VERTICAL_LIFT_M   = 0.10             # 폐기 전 상승 높이
FACTORY_FLOOR_Z_M        = 0.0023           # 폐기 목표 Z(공장 바닥)
```

`INSPECTION_CELL_CENTER_WORLD`/`INSPECTION_TCP_WORLD`는 원본 `grip_cell_fianl.py`(v4, 다른 씬 `factory_work_set_screw_3.usd` 기준)의 STEP 도면 절대좌표를 그대로 못 쓴다는 걸 실제로 시도해서 확인한 뒤(RMPFlow가 목표 25cm 앞 관절 한계에서 멈춤) 통합 씬에서 재실측한 값이다(`grip_cell_node.py:103-114`).

## 3. `main.py` — 9개 노드 std_srvs/Trigger 오케스트레이션

`main.py`는 Isaac Sim `SimulationApp` 기동, USD/로봇 로드, `BatteryFactoryTask`(팀 공용 Task) 구성, 그리고 아래 서비스 노드들을 한 프로세스 안에서 만들어 `rclpy.spin_once()`로 매 프레임 폴링하는 **단일 이벤트 루프**로 통합한다(멀티스레드 executor가 아니라, 각 노드가 자기 `_handle_run()` 안에서 `world.step()`을 직접 반복하는 블로킹 서비스 패턴 — 노드 간 실행은 서비스 호출 체인으로 직렬화된다).

### 9개 노드 체인 (Pallet → Worktable → Unscrew → … → CompletedPack)

```text
 1. VG10PalletNode          /vg10_pallet/run_pallet_to_conveyor   [팀원]
        │  파레트 배터리 → 컨베이어 적재, 컨베이어 게이트가 배터리 도착 감지
        ▼
 2. VG10WorktableNode       /vg10_worktable/run_pick_place        [팀원]
        │  컨베이어 → 작업대 이송 완료 시 client.call_async(/start_screw_process)
        ▼
 3. ScrewDisassemblyNode    /start_screw_process                  ★ 본인
        │  나사 4개 분해 완료 → client.call_async(/start_battery_cover_drop)
        ▼
 4. BatteryCoverDropNode    /start_battery_cover_drop              [팀원]
        │  뚜껑 폐기 완료 콜백 → grip_cell_node.request_start()  (다음 프레임 update()에서 시작)
        ▼
 5. GripCellNode            /start_grip_cell_process                ★ 본인
        │  셀 1개당 client.call_async(/inspect_cell) ↴
        │                                            │
        │  ┌─────────────────────────────────────────┘
        │  ▼
 6. cell_inspection_node.py /inspect_cell (별도 프로세스)           [팀원, ResNet-34]
        │  (GripCellNode로 응답 반환, 전압과 AND)
        │  new_case 4/4 완료 → client.call_async(/suction_cover_close)
        ▼
 7. SuctionCoverCloseNode   /suction_cover_close                    [팀원]
        │  뚜껑 안착 완료 → _run_screw_tightening() → client.call_async(/start_screw_tightening)
        ▼
 8. ScrewTighteningNode     /start_screw_tightening                 ★ 본인
        │  나사 4개 조임 + 팩 동결 완료 → _trigger_case_outfeed() → client.call_async(/start_case_outfeed)
        ▼
 9. CaseOutfeedNode         /start_case_outfeed                     [팀원]
        완성 케이스를 VG10 흡착팔로 재파지 → 컨베이어(CASE_OUTFEED_DESTINATION_POSITION)로 복귀
```

이 9개가 "Pallet → CompletedPack"의 실제 실행 체인이다. 다만 완전히 일직선은 아니다 — `VG10PalletNode`(1번)의 `/vg10_pallet/run_pallet_to_conveyor`는 외부에서 배터리 1개당 한 번씩 걸어 주는 시작 트리거일 뿐 아니라, **`GripCellNode`(5번)가 셀 4개를 다 비운 source casebase를 폐기 파지하는 순간 같은 서비스를 다시 호출**한다(`_trigger_pallet_at_case_discard()`, `grip_cell_node.py:1859-1872`) — 빈 casebase를 컨베이어로 실어 내보내는 용도로 1번 노드를 재사용하는 것이다. `VG10PalletNode` 자체는 자기 자신을 반복 호출하는 self-trigger 루프가 없다(`vg10_worktable_node.py`와 달리).

이 외에 `main.py`가 `spin_once`로 함께 폴링하는 노드가 두 개 더 있는데, 위 9단계 체인에는 포함되지 않는다.

- **`BatteryVoltageServer`** — `/check_voltage` Trigger 서비스를 외부 진단용으로 제공하지만, `GripCellNode`는 위 §2에서 설명한 대로 같은 프로세스 안에서 `sample_voltage()`를 **직접 콜백 호출**한다(서비스 왕복이 아니다). 같은 프로세스 안에서 자기 자신의 서비스 응답을 기다리면 `spin_once`가 돌 기회가 없어 교착되기 때문이다(`grip_cell_node.py:825-827`).
- **`VG10OutfeedNode`** — 컨베이어 마지막 구간 → 출고 팔레트 전용 5번째 로봇. `OUTFEED_SOURCE_PRIM_PATHS`/`OUTFEED_ORDER`/`OUTFEED_PALLET_DESTINATION_POSITION`이 전부 placeholder(빈 dict/리스트/영벡터)라서, 서비스가 호출돼도 "옮길 대상이 없습니다"로 안전하게 끝나는 **미완성 스캐폴딩**이다(`main.py:344-350` 주석에 TODO로 명시).

역량기술서의 "9개 노드 orchestration" 서술은 이 9단계 체인(**VG10×3**=Pallet/Worktable/CaseOutfeed, **Screw×2**=Disassembly/Tightening, **Cover×2**=Drop/Close, **GripCell×1**, **CNN×1**)과 정확히 일치한다.

### 왜 std_srvs/Trigger인가 (Action이 아니라)

각 단계는 "성공/실패 + 메시지"만 필요한 1회성 블로킹 작업이고(중간 진행률 피드백이나 취소가 필요 없음), 다음 단계 호출도 같은 방식의 `client.call_async()` 한 줄이면 충분하다. Action 서버였다면 goal/feedback/result 콜백을 노드마다 배선해야 하는데, 어차피 각 노드가 `_handle_run()` 안에서 완료까지 블로킹으로 도는 구조라 Action의 피드백 채널을 쓸 데가 없다. 대신 이 방식의 대가는 뒤 §4의 알려진 이슈에 정리한 실패 처리 취약성이다.

## 4. 알려진 이슈

- **전압 임계값 문서-코드 불일치(§2에서 상세)**: `grip_cell_node.py` docstring/`docs/INTEGRATION_NOTES.md`는 11.0V, 실제 `main.py:2450`은 9.0V. 코드 값이 최신이며 맞다 — 문서를 갱신해야 하는 쪽은 문서다.
- **체인 중간 실패 시 복구 로직 없음**: 9단계 체인은 전부 `client.call_async()` + 완료까지 blocking wait이다. 예를 들어 `ScrewTighteningNode._trigger_case_outfeed()`가 `/start_case_outfeed` 응답을 5초(서비스 준비) / 300초(완료) 안에 못 받으면 `TimeoutError`/`RuntimeError`를 던지는데, 이 시점에 완성 팩은 이미 kinematic으로 동결된 상태로 남고 재시도·롤백 로직은 없다 — 사람이 개입해 Stop/Reset해야 한다.
- **3대의 M0609가 명시적 락 없이 서비스 호출 순서로만 직렬화**: `screw_disassembly_node.py`/`screw_tightening_node.py`는 "같은 로봇(`m0609_screw_robot`)을 서비스 호출 순서가 보장하니 동시 접근이 없다"고 주석으로 명시하지만(`screw_tightening_node.py:94-96`), 이는 코드로 강제된 상호배제가 아니라 **호출 순서에 대한 암묵적 가정**이다. 외부에서 두 서비스를 동시에 호출하면 방어 코드가 없다.
- **`HOME_JOINT_POSITIONS`의 `+0.52 rad` (joint_1)이 실측이 아닌 추정치**: `screw_tightening_node.py:33-39` 주석에 "실측 아님, 실행하면서 조정 필요"라고 직접 명시돼 있다.
- **`CELL_PICK_X_CORRECTION_M = {1: 0.003}`**: cell_1에만 적용되는 +3mm 보정이 하드코딩돼 있고 나머지 셀은 보정이 없다 — 관측 기반 재현이 아니라 1회 실측값이라 배치가 바뀌면 다시 맞춰야 한다.
- **`GripCellNode.update()`의 예외 처리**: `_run_process()`에서 발생한 예외를 `_last_error`에 담고 로그만 남긴 뒤 **재발생시키지 않는다**(`grip_cell_node.py:950-961`). 주석에 "그대로 raise하면 Isaac Sim이 OmniGraph 정리 중 세그폴트를 낸 사례가 있었다"고 남아 있어 의도적인 선택이지만, 이는 셀 처리 도중 실패해도 다음 사이클이 조용히 `WAIT_SOURCE`로 리셋된다는 뜻이라 실패를 감지하려면 로그를 계속 봐야 한다(별도 알림/상태 API 없음).
- **`VG10OutfeedNode`는 좌표 미입력 placeholder**: §3 참고, 5번째 로봇(출고 팔레트 이송)은 아직 실동작하지 않는다.
- **RMPFlow 조인트 제한을 URDF/YAML 사본으로 굽는 방식이 파일 두 벌을 만든다**: `screw_tightening_node.py`와 `grip_cell_node.py`(`IntegratedRmpRunner`)가 각각 `_generated_screw_tightening_*`/`_generated_grip_cell_*` 파일을 `Path(__file__).resolve().parent`(=`controller/`)에 런타임 생성한다. 두 로직이 동일한 패턴을 복붙한 것이라 향후 셋째 케이스가 추가되면 공통 유틸로 뽑는 게 낫다.
