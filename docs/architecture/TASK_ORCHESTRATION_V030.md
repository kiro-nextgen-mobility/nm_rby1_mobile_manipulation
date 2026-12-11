# 공통 Task/Plan 실행 경로 v0.3.0

기존 언어·인식·Semantic DB·Nav2·전신 제어를 ROS 2 업무 계약으로 연결합니다. 기존 제어기와 공통 속도·준비 자세·물리 판정 기준을 재사용합니다.

## 실행 구조

```mermaid
sequenceDiagram
  participant U as 자연어 클라이언트
  participant O as Task 오케스트레이터
  participant L as 언어 파서
  participant M as Semantic DB
  participant C as Capture/Freeze
  participant S as Plan 제어권 소유자
  participant R as 기존 연속 실행기
  U->>O: ExecuteTask(instruction, request_id)
  O->>L: ParseInstruction
  O->>M: 관측 기반 물체·목적지 조회
  opt DB에 필요한 관측 없음
    O->>C: CaptureScene
    C->>M: 관측 저장·동일 원본 재조회
    O->>M: 다시 조회
  end
  O->>S: ACQUIRE lease
  O->>S: ExecutePlan(typed plan, lease_token)
  S->>R: 단일 SDK 소유 프로세스
  R->>C: 실행 직전 새 관측·FreezeTargets
  R->>R: IK·충돌·원본 시각·공통 설정 검증
  R->>R: 접근·Nav2 인계·블렌딩·조작
  R->>R: 실측 hold·SDK 종료
  R-->>S: SDK_CLOSED 증거
  S-->>R: 센서 복구 허용
  R->>R: 4대 복구 ACK·새 장면 검증
  R-->>S: 물리 결과·준비 자세·정리 결과
  S-->>O: Plan Action 최종 결과
  O->>S: RELEASE lease
  O-->>U: Task Action 최종 결과
```

DB는 마지막 카메라 관측의 의미·station을 해석하는 문맥이다. 오래된 DB 좌표로 조작하지 않는다. 실행기는 새 관측의 원본 시각·기하·후보 ID를 검증한 뒤 고정 목표를 사용한다. 소스와 목적지의 카메라 시각은 각각 보존하며 가짜 공통 시각을 만들지 않는다.

## 공개 API

| API | 형식 | 역할 |
| --- | --- | --- |
| `/rby1/tasks/execute` | `ExecuteTask` Action | 자연어 작업, 진행·취소·최종 결과 |
| `/rby1/tasks/status` | `TaskStatus` Topic | 최신 업무 단계, transient local |
| `/rby1/language/parse` | `ParseInstruction` Service | 기존 Gemma 해석·원문 검증 |
| `/rby1/semantic/query` | `QuerySemantic` Service | world 관측 레코드 조회 |
| `/rby1/perception/capture_scene` | `CaptureScene` Service | 별도 관측 worker, 불변 원본·해시 반환 |
| `/rby1/perception/observations` | `ObservationBatch` Topic | 원본 카메라 정보와 기하 관측 |
| `/rby1/perception/freeze_targets` | `FreezeTargets` Service | 검증된 관측의 후보 고정 |
| `/rby1/control/lease` | `ControlLease` Service | 명령 소유권 획득·갱신·해제 |
| `/rby1/skills/execute_plan` | `ExecutePlan` Action | 검증한 연속 작업을 한 SDK 소유자로 실행 |
| `/rby1/control/status` | `ControlStatus` Topic | 제어권·상태 나이·송신 간격 |

v0.2.0 IDL 13개는 바이트 단위로 유지했다. `TaskStep`, `TaskPlan`, `ExecutePlan`, `CaptureScene` 4개를 추가했다. 기존 `SHORT_PICK_PLACE=5` 서버와 Plan 서버를 동시에 띄우지 않는다. 두 서버는 같은 lease 서비스 이름과 OS SDK 소유권 잠금을 사용한다.

## 지원 범위와 공통 설정

물체 catalog는 red/blue can, yellow/pink box, cart_left_bin, sink_basket, apple/orange/lime이다. 두 지시는 줄바꿈 또는 세미콜론으로 명시한다. 지원하지 않는 조합·순서는 거부하고 임의로 재정렬하지 않는다.

| 계획 | 기존 실행 정책 |
| --- | --- |
| 빨간 캔→분홍 박스; 파란 캔→노란 박스 | `two_table_continuous` |
| 빨간 캔→카트 왼쪽 bin; 과일 3개→싱크대 바구니 | `cart_sink_continuous` |
| 캔 하나→관측된 container | `can_transfer`, 전체 기하 사전 검사 필요 |

can transfer의 코드상 조합 수와 실제 검증한 조합 수를 구분한다. 기존 두 테이블 정책의 두 번째 파란 캔 pick은 도착한 베이스를 고정하며, 자동 재정렬을 추가하지 않았다.

`configuration_id`는 공통 제어 설정 6개 파일 내용의 SHA-256에서 계산한다. 공통 속도 프로필과 안전 한도를 사용한다. station별 충돌 형상·작업 heading·목적지 기하·기존 파란 캔 협응 경로의 시간 배분은 다를 수 있다. 기존 경로별 설정을 모두 없앤 것으로 표현하지 않는다. 8mm 몸통 XY, 45mm slip, 40ms 원본 시점 정합, 0.5초 상태 신선도, 시작 목표 7초 기준을 유지한다.

## 수명·실패 처리

Task와 Plan은 요청 ID·내용 해시·최종 결과를 SQLite 원장에 저장한다. 같은 요청의 재전달은 물리 재실행 없이 결과를 재사용한다. 제어 결과가 불확실하면 다음 소유권을 차단한다. 취소와 lease 만료도 SDK 정리와 센서 복구를 거친 후 반환한다.

실행 중 센서 신선도 오류는 실패다. SDK가 실제 종료되고 실측 hold가 확인된 이후에만 센서 복구 구간으로 전환한다. 복구 중의 일시적인 센서 공백을 동작 중 오류로 덮어쓰지 않으며, 새 장면 검증에 실패하면 성공을 반환하지 않는다. `integrated_result.json`의 물리 통과 증거가 없는 조기 종료는 완료로 취급하지 않는다.

## 실행

최초 설치와 장비 연결은 [설치 안내](../INSTALLATION.md), 설치된 환경의 네 터미널 실행은 [간단 실행](../../scripts/QUICK_START.md)을 따릅니다. 전체 시스템이 준비되면 3090 Ti에서 SSH wrapper로 지시할 수 있습니다.

```bash
bash scripts/thor.sh task "빨간 캔을 노란색 박스에 넣어줘"
bash scripts/thor.sh task "빨간 캔을 분홍색 박스에 넣어줘; 파란 캔을 노란색 박스에 넣어줘"
```

새 명령은 앞선 작업의 완료·SDK 정리·센서 복구가 끝난 뒤 요청합니다. 같은 작업을 초기 배치부터 반복하려면 장면을 준비한 상태로 다시 시작합니다. 하나의 연속 계획 안에서는 두 지시 사이에 장면을 reset하지 않습니다.

ROS 설치본과 명시한 Python 제어 backend를 함께 사용합니다. SDK·모델 가중치·로봇/장면 자산까지 포함하는 독립 바이너리 배포본은 아닙니다.
