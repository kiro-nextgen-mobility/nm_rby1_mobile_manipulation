# Thor–3090 Ti 시뮬레이터 게이트웨이 제안

기존 단거리 실행기 `run_frozen_blend → yellow_can_trial.execute_integrated`의 입출력 계약이다. 3090 Ti 게이트웨이가 아래 JSON을 전달하면 Thor의 IO 어댑터가 기존 함수에 같은 형태로 반환한다. 관절 및 베이스 명령은 Thor의 기존 단일 SDK 스트림을 사용한다.

## SDK 주소

Thor 실행 환경에 `export RBY1_SDK_ADDRESS=${RBY1_THOR_DDS_PEER}:50051`을 지정한다. 어댑터는 설정의 `sdk_address`, 환경 변수 `RBY1_SDK_ADDRESS`, 기본값 `127.0.0.1:50051` 순으로 주소를 선택한다. 모델은 기존 `a`를 사용한다.

## 상태

| 제안 ROS 2 토픽 | 기존 페이로드 | 필수 내용 |
|---|---|---|
| `/rby1/sim/scene_state` | `rby1_frame_snapshot.json` | `wall_time_unix`, `simulation_time_s`, `world_transforms.base`, `world_transforms.link_right_arm_6`, `visual_goal.world_position_m`. `visual_goal.orientation_xyzw`와 `joint_positions_rad`는 원본에 있으면 유지한다. |
| `/rby1/sim/gripper_state` | `rby1_gripper_state.json` | `wall_time_unix`, `mode`, `hands[].side`, `hands[].moving`, `last_request`, `pantry_object_contacts`, `pantry_table_contacts`, `full_body_furniture_contacts`, `full_body_furniture_contact_event_count`, `full_body_furniture_recent_events`, `full_body_furniture_monitor`. |
| `/rby1/sim/pantry_state` | `rby1_pantry_state.json` | `wall_time_unix` 및 `two_tables.objects[]`의 `id`, `position_world_m`, `kinematic_enabled`. 빨간 캔 ID는 `red_can`이다. |

- 우선 기존 JSON 전체를 손실 없이 전달한다. 토픽은 `std_msgs/msg/String` JSON, 상태는 Best Effort / Volatile / Keep Last 1을 제안한다. ROS 도메인 1과 Cyclone DDS를 사용한다.
- 두 변환은 Isaac Sim의 동일한 `world` 기준 4×4 행렬이다. 평행 이동은 미터, 관절값은 라디안, 쿼터니언은 XYZW 순서다. 기존 실행기가 `inv(T_world_base) @ T_world_goal`과 손목→TCP 오프셋을 적용한다. 동작 목표는 ROS RGB-D 관측과 Semantic DB에서 연결한다. 장면의 `visual_goal` 값은 기존 입력 구조를 위한 필드이며 실행기가 고정 후보로 덮어쓴다.
- 타임스탬프는 원본 발행 시각을 유지한다. 게이트웨이는 오래된 데이터를 재발행해도 시각을 갱신하지 않는다. Thor와 3090 Ti의 시스템 시계를 동기화하고 실제 장면 갱신 간격과 상태 나이를 측정한다. 기존 장면 제어기는 0.5초 초과 상태를 거부하고, 로컬 장면·그리퍼 리더는 3초 한도를 사용한다. 카메라의 1 Hz와 별개로 장면은 기존 루프를 따라갈 수 있게 공급한다. 기존 렌더 정책의 장면 폴링 요청은 0.025초다.
- 접촉 항목은 기존 USD 경로와 필드명을 유지한다. 물체별 접촉의 `body` 문자열은 반대편 손가락 접촉 판정에 사용되고, 가구 접촉의 `hand_body`와 `environment_body`는 충돌 가드에 사용된다. 전신 접촉 이벤트 카운터는 세션 내에서 단조 증가해야 한다. 모니터 미가동과 접촉 0건을 구분한다.
- 캔 상태는 미끄러짐, 실제 들어올림, 박스 내부 배치 판정에 사용한다. 관절 상태와 준비 자세 복귀 판정은 SDK를 사용한다.

## 그리퍼 요청과 응답

`/rby1/sim/gripper/request`에 기존 요청 JSON을 보낸다. 요청과 응답은 Reliable / Volatile을 제안한다.

```json
{"id":"<uuid>","action":"grasp_force","side":"right","closure":1.0,"force_n":5.0}
```

- 기존 값은 `action = open | close | grasp_force`, `side = right | left | both`, `force_n = 0..10` N이다. 단거리 실행기는 오른손 `open`과 `grasp_force` 5 N을 사용한다.
- `/rby1/sim/gripper/ack`는 물리 스레드가 반영한 `last_request`를 그대로 보낸다. 동일 응답을 `gripper_state.last_request`에도 유지한다. 성공은 `{"id":"<uuid>","ok":true,"action":"grasp_force"}`, 실패는 `{"id":"<uuid>","ok":false,"error":"<reason>"}`이다.
- 수신을 실제 적용 성공으로 응답하지 않는다. 게이트웨이는 동일 ID의 재전송을 중복 실행하지 않고 이전 응답을 반환한다. 기존 실행기의 5초 확인 기한과 `hands[].moving`을 이용한 대기 조건을 유지한다.

## 카메라 렌더링 제어

`/rby1/sim/render/request` 및 `/rby1/sim/render/ack`에 Reliable / Volatile JSON을 제안한다. 요청 구조는 기존 `rby1_rgbd_render_policy.json`과 동일하다.

```json
{
  "id": "<lease-id>",
  "frozen_owner": "<lease-id>",
  "active_camera_ids": [],
  "release_render_products": true,
  "expires_wall_time_unix": 1793950000.0,
  "scene_poll_interval_wall_s": 0.025,
  "preview_resolution_wh": [1280, 720]
}
```

- ID 1–4는 `table1`, `table2`, `cart`, `sink`다. 정지 요청은 빈 목록, 복구 요청은 새 ID와 `[1,2,3,4]`를 사용한다. `release_render_products`는 공통 속도 프로파일의 렌더 정책에서 정하고 `preview_resolution_wh`는 선택 항목이다.
- 적용 후 카메라별로 `id`, `camera_id`, `render_enabled`, `render_product_released`, `wall_time_unix`, `preview_resolution_wh`를 응답한다. Thor는 같은 ID의 카메라 4대 응답을 대조한다. 기존 정지 확인 기한은 15초다.
- 기존 10초 리스와 0.5초 갱신을 유지한다. 만료 시 렌더링을 복구하며 렌더 정지 중에도 물리와 접촉 상태를 계속 전달한다. 기존 재관측 창이 필요하면 `rby1_rgbd_live_window.json`의 `id`, `owner`, `expires_wall_time_unix`를 별도 요청으로 전달한다.

## 연결 범위

3090 Ti는 기존 공유 메모리 읽기와 시뮬레이터 요청 파일의 원자적 쓰기를 담당한다. Thor에서는 장면·그리퍼·물체 상태 및 렌더 요청 IO를 게이트웨이로 교체하고 기존 제어기·판정·공통 속도·준비 자세를 유지한다. 런처의 ROS 관측 입력과 계획 파일 의존성은 별도 연결 항목이다. 실제 동작 전에는 상태 토픽의 필수 필드와 신선도부터 읽기 전용으로 점검한다.

### 2026-11-11 연속 작업 상태 확장

`/rby1/sim/sink_station_state` (`std_msgs/msg/String`)는 원본 `rby1_sink_station_state.json`을 전달한다. `pantry_state`에도 실제 동적 물체 측정 이후의 `simulation_time_s`를 기록한다. 기존 필드는 유지한다. QA 물체 위치와 TCP를 비교할 때는 원본 시뮬레이션 시각이 0.04초 이내인 관측 샘플을 사용하고, 선택한 샘플의 원본·수신 시각에도 기존 신선도 가드를 적용한다. 최신 샘플이라는 이유만으로 서로 다른 시점의 좌표를 혼합하지 않는다. 보간이나 타임스탬프 재작성은 하지 않는다.
