# 시연 영상

아래 영상은 기존에 촬영한 시뮬레이션 기록입니다. 각 파일은 같은 저장소에 보관하며, 미리보기 또는 영상 파일 링크에서 열거나 내려받을 수 있습니다.

외부 장면 에셋의 제작자·라이선스와 캡처 재사용 범위는 [에셋·영상 고지](MEDIA_ATTRIBUTION.md)를 따릅니다.

| 시연 | 영상 파일 | 실행 범위 |
| --- | --- | --- |
| [단거리 캔 옮기기](assets/demos/short.jpg) | [약 1분](media/RBY1_Short_Common_20261104.mp4) | 3090 Ti 로컬 Isaac Sim, 빨간 캔→노란 박스 |
| [두 테이블 연속 운반](assets/demos/two-tables.jpg) | [약 3분 19초](media/RBY1_Long_Common_20261104.mp4) | 로컬 Isaac Sim, 빨간 캔→분홍 박스 후 파란 캔→노란 박스 |
| [카트 투입과 싱크대 정리](assets/demos/cart-sink.jpg) | [약 3분 38초](media/RBY1_Cart_Sink_Common_20261104.mp4) | 카트 장면과 개선된 후속 과일 실행을 연결한 편집본 |
| [베이스·몸통·팔 협응](assets/demos/whole-body.jpg) | [약 53초](media/RBY1_Whole_Body_Reach_20261104.mp4) | 높이·거리·방향이 다른 손끝 목표 다섯 개 도달 |
| [움직이는 손 위의 사과 파지](assets/demos/moving-hand.jpg) | [약 14초](media/RBY1_Moving_Hand_Apple_20261117.mp4) | 로컬 동적 파지 진단, 손은 파지·들기 중에도 이동 |
| [굴러가는 사과 추적·파지](assets/demos/rolling-apple.jpg) | [약 17초](media/RBY1_Rolling_Apple_Grasp_20261117.mp4) | 로컬 동적 파지 진단, RViz는 같은 성공 실행의 기록 재생 |

파일의 SHA-256, 재생 시간, 해상도와 미리보기 추출 시각은 [영상 목록](media/demo_manifest.json)에 있습니다. 영상 파일은 재인코딩하지 않았습니다. 동적 사과 두 편의 파일 해시는 당시 제작 기록과 일치합니다.

## 동적 파지의 범위

동적 사과 영상은 기존 RGB-D 인식·추종·IK·물리 파지를 연결한 로컬 진단입니다. Thor Task/Plan Action이나 실로봇에서 검증한 결과로 표현하지 않습니다. 굴림 시연은 반지름 35mm 구형 충돌 근사를 사용한 특정 조건의 단일 성공 기록입니다. 녹색 파지 마커는 선택된 기하 기반 후보이며 학습 모델의 파지 생성 결과라는 주장은 포함하지 않습니다.

[사용자 매뉴얼 PDF](manual/RBY1%20사용자%20매뉴얼.pdf) · [실행 방법](../scripts/QUICK_START.md)
