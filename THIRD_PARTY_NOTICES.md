# 외부 코드·모델·에셋 고지

이 고지는 이 저장소에 포함된 외부 원본과 별도 설치하는 주요 구성 요소를 구분합니다.
외부 원본의 권리·라이선스를 프로젝트의 AGPL로 대체하지 않습니다.
원문 복사본의 출처는 [LICENSES/README.md](LICENSES/README.md)에 있습니다.

## 1. 포함된 기존 자체 ROS 2 코드 — MIT

대상: `integrations/legacy_ros2/sm_natural_language_task/`,
`integrations/legacy_ros2/sm_semantic_map/`.
기존 작업 공간에서 가져온 parser와 Semantic DB이며 원본 `package.xml`과
`setup.py`의 **MIT** 선언, 기존 저작자·관리자 표시를 유지합니다.
`rby1_language`와 `rby1_semantic_memory` 설치본에 포함되는 backend에도 적용됩니다.

[MIT 허가·면책 본문](LICENSES/MIT.txt)과 각 패키지의 독립 `LICENSE`를 함께 제공합니다.
저작권 고지: `Copyright (c) 2026 RBY1 Project contributors`.
원래 전달본에 독립 LICENSE와 명시적 저작권 문구가 없었다는 사실은 출처 기록에 유지합니다.
2026-12-11 프로젝트 권리자가 공개·라이선스 권한을 확인하여 이번 배포본의 고지를 보완했습니다.
원본 파일별 해시와 메타데이터 수정 범위는 `integrations/legacy_ros2/PROVENANCE.json`에 남아 있습니다.

## 2. 기존 자체 전역 경로 계획기 — AGPL-3.0-only

원본: [hyunwookoo13/usv-colreg-navigation](https://github.com/hyunwookoo13/usv-colreg-navigation),
revision `827494080d036745d7374445970ce3af56e1eb98`,
`nex1_global_path_planner`의 C++ 코어·헤더·메타데이터.

이 프로젝트에 포함된 코어·헤더·메타데이터와 JSON 어댑터·CMake wrapper는
**AGPL-3.0-only**로 제공합니다. 저작권 고지는
`Copyright (c) 2026 RBY1 Project contributors`입니다.
2026-12-11 프로젝트 권리자가 이 코드의 공개와 라이선스 지정 권한을 확인했습니다.
[계획기 LICENSE](integrations/usv_global_planner/upstream/LICENSE)와
[NOTICE](integrations/usv_global_planner/upstream/NOTICE)를 함께 제공합니다.
과거 원본의 `Proprietary` 선언과 원본 해시·현재 overlay는 `PROVENANCE.json`에 남기며,
이 허가가 다른 저장소 전체나 포함하지 않은 소스의 라이선스까지 변경한다고 주장하지 않습니다.

## 3. 제조사 시뮬레이터와 수정분

원본: [RainbowRobotics/rby1-sim-isaac](https://github.com/RainbowRobotics/rby1-sim-isaac),
submodule revision `e2415548e5d6db712ecbff2074741b70261d0cbf`.
제조사 배포처에서 별도 취득합니다.

원본의 `src/rby1_robot.py`, `src/rby1_task.py`, `src/simulation.py`에는 다음 고지가 있습니다.

```text
SPDX-FileCopyrightText: Copyright (c) 2020-2025 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
SPDX-License-Identifier: Apache-2.0
```

위 고지를 보존하고 [Apache-2.0 전문](LICENSES/Apache-2.0.txt)을 함께 제공합니다.
프로젝트 변경 파일·범위는 `simulator_patches/NOTICE.md`에 명시합니다.
원본이 들어 있는 패치 문맥에도 원본 조건이 유지되며, 프로젝트 작성 변경분은
AGPL-3.0-only로 제공합니다. 수정된 전체 소스를 재배포하면 각 수정 파일에도
변경 사실·일자와 해당 라이선스 고지를 유지해야 합니다.

이 설명은 Docker 이미지, SDK 실행파일, Kit, 로봇 모델, 텍스처 전체가
Apache 또는 AGPL이라는 의미가 아닙니다. `docker/run.sh` 등 별도 SPDX가 없는
원본의 조건도 이 고지로 새로 부여하지 않습니다.

## 4. Tesollo DG3F-B 메시·URDF — BSD-3-Clause

원본: [tesollodelto/dg3f_b_ros2](https://github.com/tesollodelto/dg3f_b_ros2),
revision `ba1de39026b59b6e009479da2bcbbc08c5d54643`, `dg3f_b_description`.
`assets/grippers/dg3f_b/source/`에 포함된 원본 메시·URDF는
[원본 LICENSE](assets/grippers/dg3f_b/source/LICENSE)를 그대로 유지합니다.
설치본용 [동일한 BSD-3-Clause 사본](LICENSES/Tesollo-BSD-3-Clause.txt)도 함께 제공합니다.
LICENSE의 `Copyright (c) 2026, Tesollo`와 URDF의
`Copyright (c) 2025 Tesollo Inc.` 고지를 각각 보존합니다.
프로젝트가 생성하는 장착·물리 구성은 원본 모델의 별도 권리를 없애지 않습니다.

## 5. Ultralytics·YOLOE — AGPL

외부 의존성 **Ultralytics 8.4.90**의 `YOLOE`를 직접 import합니다.
모델 파일 이름은 `yoloe-11s-seg.pt`이며 가중치는 Git에 포함하지 않습니다.
[해당 버전 LICENSE](https://github.com/ultralytics/ultralytics/blob/v8.4.90/LICENSE)와
[공식 라이선스 안내](https://www.ultralytics.com/license)를 따릅니다.
AGPL 전문은 최상위 [LICENSE](LICENSE)에도 제공합니다.
별도 Enterprise 계약을 보유한다고 가정하지 않습니다.
외부 설치 패키지의 저작권·라이선스 고지는 그 배포본과 함께 보존합니다.

## 6. Apple MobileCLIP — 소프트웨어와 모델 조건 구분

YOLOE 텍스트 임베딩 경로에서 `mobileclip_blt.ts`를 사용합니다.
소프트웨어는 **MIT**, 모델은 **Apple Machine Learning Research Model License Agreement**입니다.

- 소프트웨어: `Copyright © 2024 Apple Inc.` — [원본 MIT 고지](LICENSES/MobileCLIP-software-MIT.txt).
- 모델: `Copyright (C) 2025 Apple Inc. All Rights Reserved.` — [원본 모델 약관](LICENSES/MobileCLIP-model-terms.txt).
- 모델은 비상업적 과학 연구·학술 개발 범위이며 상업적 이용·제품 개발·상용 제품이나 서비스 사용은 허용 범위에서 제외됩니다.
- 모델 또는 파생 모델 재배포 시 약관 사본, 아래 고지와 파생 변경 표시가 필요합니다.

> Apple Machine Learning Research Model is licensed under the Apple Machine Learning Research Model License Agreement.

원본: [apple-aiml-research/ml-mobileclip](https://github.com/apple-aiml-research/ml-mobileclip).
가중치는 별도 준비하며 Git에는 포함하지 않습니다. 변환·재포장된 파일 이름이
같다는 이유로 모델의 원래 사용 제한이 없어지는 것은 아닙니다.
소프트웨어를 별도 묶음으로 재배포할 때는 원본 `ACKNOWLEDGEMENTS`의 하위 구성 요소 고지도 유지합니다.

## 7. Ollama와 Gemma 3 4B

Ollama API의 **`gemma3:4b`**를 사용합니다. Ollama 프로그램은
[MIT](LICENSES/Ollama-MIT.txt), Gemma 모델은
[Gemma Terms of Use](https://gemma.ai/resources/terms/)와
[Prohibited Use Policy](https://gemma.ai/resources/prohibited_use_policy/)를 따릅니다.
Ollama의 MIT 허가가 Gemma 가중치에 대한 MIT 허가를 뜻하지 않습니다.

Gemma는 Git에 포함하지 않습니다. 모델·파생 모델을 재배포하거나 모델 기능을
호스팅할 때는 적용되는 약관 사본·사용 제한 전달·변경 표시 등 해당 요건을 따릅니다.
모델 파일 배포 시 필요한 원문 고지는 [Gemma-NOTICE.txt](LICENSES/Gemma-NOTICE.txt)에 제공합니다.

## 8. RBY1 SDK — 외부 설치 의존성

**`rby1-sdk==0.10.0`**, [RainbowRobotics/rby1-sdk](https://github.com/RainbowRobotics/rby1-sdk).
[원본 Apache-2.0 LICENSE](LICENSES/RBY1-SDK-Apache-2.0.txt)와
[원본 NOTICE](LICENSES/RBY1-SDK-NOTICE.txt)를 제공합니다.
SDK 바이너리는 Git에 포함하지 않습니다. SDK에 들어 있는 Eigen, gRPC 등
하위 라이브러리는 원본 NOTICE에 기재된 별도 조건을 유지합니다.

## 9. 장면 에셋과 미디어

Lightwheel AI의 `Refrigerator031`, `Sink054`, `Microwave031`, `ElectricKettle001`은
**CC BY-NC 4.0**입니다. [원문](LICENSES/Lightwheel-CC-BY-NC-4.0.txt)을 제공하며
`lightwheel_` 식별자와 출처 표시를 유지합니다. NVIDIA Isaac 원본 에셋·Kit·Docker
이미지는 각 취득 배포본의 약관을 따릅니다.
원본 USD·텍스처 팩은 Git에 포함하지 않습니다.
출처, 장면 적용 변경과 영상·캡처의 표시 범위는 [에셋·영상 고지](docs/MEDIA_ATTRIBUTION.md)를 따릅니다.
NVIDIA 공식 [Isaac Sim 6.1 라이선스 FAQ](https://docs.isaacsim.omniverse.nvidia.com/6.1.0/common/license-faq.html)는
시뮬레이터를 내부 실행하고 영상·보고서·데이터 등 결과물만 제공하는 경우와
Kit·시뮬레이터 자체를 재배포하거나 서비스로 제공하는 경우를 구분합니다.
현재 저장소는 자체 소스·설정과 연구 시연 결과를 제공하며, NVIDIA 실행 환경·원본 에셋 팩은 배포하지 않습니다.

## 10. 그 밖의 설치 의존성

ROS 2, Nav2, Cyclone DDS, NumPy, SciPy, PyTorch, OpenCV, Pillow, OpenUSD,
OSQP, Matplotlib, PyYAML, requests, nlohmann/json 등은 설치된 각 배포본의
라이선스·저작권·하위 의존성 고지를 유지합니다. 의존성 목록과 lock 파일은
설치 구성을 설명하며 해당 패키지 전체의 소스·바이너리를 이 저장소에 포함한다는 뜻은 아닙니다.
컨테이너·설치 환경을 통째로 재배포한다면 포함된 전체 의존성의 고지를 별도로 갖춰야 합니다.
이 문서는 전체 전이 의존성의 SBOM이나 외부 권리 취득 증명은 아닙니다.
