# 인터페이스 계약 v0.3.0

IDL의 원본은 `ros2_ws/src/rby1_interfaces`이며 양쪽 ROS 배포판에서 각각 생성합니다. Humble의 빌드 결과·Python extension을 Jazzy/ARM64에 복사하지 않습니다. 기본 파이프라인은 `ExecuteTask → ExecutePlan`과 Capture/Freeze를 사용하며, 단거리 전용 `ExecuteSkill` 서버는 별도 실행 경로입니다.

## 업무 계층

| 이름 | 종류·타입 | 소유자 | 의미 |
|---|---|---|---|
| `/rby1/tasks/execute` | Action · ExecuteTask | orchestrator | 자연어 작업 수락·진행·결과·취소 |
| `/rby1/skills/execute_plan` | Action · ExecutePlan | mobile_manipulation | 연속 작업 계획 실행 |
| `/rby1/perception/capture_scene` | Service · CaptureScene | perception | 새 관측 수집·기하 계산 |
| `/rby1/skills/execute` | Action · ExecuteSkill | mobile_manipulation | 기존 연속 접근/파지·운반/배치·과일 정리 |
| `/rby1/navigation/transit` | Action · NavigateTransit | navigation | 정의된 확장 IDL; 기본 파이프라인의 실행 진입점은 아님 |
| `/rby1/language/parse` | Service · ParseInstruction | language | 기존 parser의 pick/place query |
| `/rby1/semantic/query` | Service · QuerySemantic | semantic_memory | 관측 이력·마지막 관측 정보 조회 |
| `/rby1/perception/freeze_targets` | Service · FreezeTargets | perception | 검증된 관측의 불변 pick/place snapshot |
| `/rby1/control/lease` | Service · ControlLease | mobile_manipulation | 작업 제어권 수락·갱신·반환 |
| `/rby1/perception/observations` | Topic · ObservationBatch | perception | 검출·피팅 결과; Reliable/Volatile/KeepLast10 |
| `/rby1/tasks/status` | Topic · TaskStatus | orchestrator | 대시보드 상태; Reliable/TransientLocal/KeepLast1 |
| `/rby1/control/status` | Topic · ControlStatus | mobile_manipulation | 제어권·가드·송신 gap; Reliable/Volatile/KeepLast1 |
| `/rby1/navigation/cmd_vel` | Topic · TwistStamped | navigation | SDK 명령이 아닌 속도 참조; BestEffort/Volatile/KeepLast1 |

액션은 ROS 기본 Reliable 서비스·결과·feedback 계약을 사용한다. 애플리케이션의 장기 결과 보관은 별도 실행 manifest/DB가 담당한다. task status는 진단용이며 과거 latched `RUNNING`을 현재 생존으로 해석하지 않는다. 노드 health와 execution/session ID를 함께 대조한다.

`ExecuteSkill`은 기존 APPROACH_PICK=1, TRANSFER_PLACE=2, SORT_FRUITS=3, RETURN_READY=4를 유지하고 SHORT_PICK_PLACE=5와 goal의 lease_token을 추가했다. 현재 서버는5번만 지원한다. 기존 스킬의 연속성을 보존하는 단위이며, 내부 세부 단계마다 ROS 액션을 쪼개지 않는다. 현재 단거리 skill 실행기를 먼저 wrapping하고 전체 시나리오를 다시 만드는 일을 피한다.

`ObjectObservation`의 `geometry_schema`/`geometry_json`은 기존 원통·테두리·바구니 피팅 구조를 손실 없이 보존하기 위한 버전 명시 필드다. 임의 코드/제어 명령을 넣지 않는다. 실제 pose가 없는 객체는 `pose_valid=false`이며 이를 파지 목표로 사용하지 않는다. 계산하지 않은 covariance/confidence/dimension을 만들어 넣지 않는다. 유효하지 않은 치수는 geometry schema에 명시한다.

## 이미 실행되는 시뮬레이터 IO

| 경로 | 메시지·QoS | 원본 의미 |
|---|---|---|
| `/rby1/cameras/{table1,table2,cart,sink}/color/image_raw` | Image rgb8 · BE/V/KL1 | RGB |
| 같은 경로의 `depth/image_raw` | Image 32FC1 · BE/V/KL1 | RGB 정렬 깊이, 미터 |
| 같은 경로의 `camera_info` | CameraInfo · BE/V/KL1 | 출력 해상도와 일치하는 K/P |
| 같은 경로의 `frame_metadata` | String JSON · BE/V/KL1 | 원본 시각·session·기하·optical 변환 |
| `/rby1/sim/{scene_state,gripper_state,pantry_state}` | String JSON · BE/V/KL1 | 기존 simulator JSON 전체 |
| `/rby1/sim/gateway_status` | String JSON · BE/V/KL1 | source age/errors, commands_enabled |
| `/rby1/sim/gripper/{request,ack}` | String JSON · Reliable/V/KL10 | idempotent 그리퍼 요청·물리 적용 응답 |
| `/rby1/sim/render/{request,ack}` | String JSON · Reliable/V/KL10 | 갱신 가능한 렌더 lease·카메라별 응답 |

BE=BestEffort, V=Volatile, KL=KeepLast. 카메라 해상도·주기·활성 목록·Reliable/BestEffort는 launch 설정을 따릅니다. 기본 간편 실행은 table1 480×360/1Hz를 사용하며, 머리 카메라는 기본 인식 경로에 포함하지 않습니다. 실제 publisher QoS와 subscriber 설정을 맞춥니다.

게이트웨이의 시뮬레이션 truth는 기존 접촉·미끄러짐·결과 가드용이다. 카메라 관측 대신 목표 위치를 만드는 통로로 사용하지 않는다. `moving:false`는 손가락 명령 보간 완료이며 실측 정착을 의미하지 않는다. OPEN 전달/물리 ACK 시각은 [계약](../network/GRIPPER_TIMING_CONTRACT_20261110.md)을 보존한다.

## 좌표와 시각

- `world`: Isaac Sim world. `map`은 내비게이션 map. **이름만 바꿔 동일하다고 취급하지 않는다.** 측정·검증한 transform만 사용한다.
- `base`: 기존 SDK 로봇 모델의 base이며 drive axle midpoint와 구분한다. 기존 +0.228m 축 오프셋과 footprint 좌표를 임의로 제거하지 않는다.
- `{camera}_optical_frame`: x오른쪽/y아래/z앞. 기존 `world_from_optical`에 USD축 변환이 이미 포함됐다. 두 번 뒤집지 않는다.
- 관절 라디안, 위치/깊이 미터, quaternion XYZW. TCP 보정은 기존 `ee_to_tcp`를 유지한다.
- 단계1은 `use_sim_time=false`. ROS header는 현재 그래프의 wall ROS clock, 원본 wall·sim 시각은 SourceStamp/metadata로 따로 보존한다. `/clock`은 이번에 추가하지 않는다. 향후 전환은 양쪽 전체 노드와 watchdog 분리 검증 후 수행한다.
- 상태 수신 후 경과·lease watchdog은 로컬 monotonic. 원본 나이는 Thor에서 검증한 상대 시계 범위와 불확실성을 포함한다. 0.5초 상한과 상대 시계 측정 만료 규칙은 유지한다. 음수를 무조건0으로 만들지 않는다.
- 시뮬레이션 시간은 궤적 진행 판단과 결과 기록에 명시적으로 사용한다. wall/sim/영상 시간을 섞지 않는다. 원본이 멈추면 게이트웨이 재발행 시각으로 신선도를 꾸미지 않는다.

## 제어권과 실패 처리

실제 SDK 스트림은 mobile_manipulation 프로세스의 한 worker만 연다. 기존 command_lock와 SDK Idle 확인을 유지한다. ROS lease는 추가 계약이며 OS/SDK 수준 독점 검사를 대체하지 않는다. navigation과 오케스트레이터는 SDK 객체를 만들지 않는다. 과거 stage1 노드와 새 motion coordinator를 동시에 켜지 않는다.

lease는 execution ID+소유자+불투명 토큰으로 갱신한다. 만료·stale reference·guard 발생 시 기존 안전 정지/실측 자세 유지 후 결과를 내보낸다. 취소는 즉시 수락했다고 정지 완료로 보고하지 않는다. 물체를 들고 있을 때 취소·실패가 OPEN으로 이어져서는 안 된다. 그리퍼 물리 ACK는 적용 확인이며 파지 성공/동작 완료와 다르다.

동일 request_id 재전송은 새 실행을 만들지 않고 기존 execution 상태/결과를 반환한다. 내용이 다른 동일 ID는 거부한다. 노드 재시작 후 불명확한 동작은 자동 replay하지 않고 관측·제어권을 확인한다. render lease는 만료 시 복구하며, 주행 lease와 독립적이다. perception/언어/DB 노드 자동 재시작은 가능하지만 모션 자동 재실행은 금지한다.

Nav2 종료/취소 시 마지막 cmd_vel을 무한 유지하지 않는다. handoff에서는 motion coordinator가 살아 있는 동일 스트림 안에서 로컬 참조로 교체한다. 연결된 참조가 없으면 안전 정지한다. 제어권을 두 프로세스 사이에 넘기는 대신 참조를 전환한다.

오류 코드는 module_contract.json의 error_codes 목록을 공통으로 사용한다. 성공 여부와 error_code를 분리하고, 모르는 결과를 success로 바꾸지 않는다.
