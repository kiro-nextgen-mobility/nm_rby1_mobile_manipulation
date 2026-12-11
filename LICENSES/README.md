# 라이선스 원문과 출처

아래 파일은 외부 구성 요소의 원문 고지를 함께 보존하기 위한 것입니다.
각 파일의 존재가 그 모델·에셋·바이너리 자체를 Git에 포함한다는 뜻은 아닙니다.
자체 코드의 라이선스는 최상위 [LICENSE](../LICENSE), 적용 범위는
[LICENSING.md](../LICENSING.md)를 따릅니다.

| 포함 파일 | 원본·적용 범위 |
| --- | --- |
| [최상위 LICENSE](../LICENSE) | [GNU AGPL v3 전문](https://www.gnu.org/licenses/agpl-3.0.txt)을 변경 없이 복사. 자체 코드에는 `AGPL-3.0-only`를 선택합니다. 전문 말미의 일반적인 적용 예시는 이 프로젝트를 `or-later`로 바꾸지 않습니다. |
| [Apache-2.0.txt](Apache-2.0.txt) | [Apache 공식 전문](https://www.apache.org/licenses/LICENSE-2.0.txt). NVIDIA SPDX 헤더가 있는 시뮬레이터 원본 코드에 적용합니다. |
| [MIT.txt](MIT.txt) | [SPDX MIT 표준 본문](https://github.com/spdx/license-list-data/blob/main/text/MIT.txt)에 프로젝트 권리자의 확인에 따라 `Copyright (c) 2026 RBY1 Project contributors`를 명시했습니다. 기존 자체 parser·Semantic DB의 MIT 허가를 유지하며 각 패키지에도 동일한 LICENSE를 제공합니다. |
| [MobileCLIP-software-MIT.txt](MobileCLIP-software-MIT.txt) | [Apple 원본 LICENSE](https://github.com/apple-aiml-research/ml-mobileclip/blob/main/LICENSE). Apple 저작권과 하위 구성 요소 안내 포함. |
| [MobileCLIP-model-terms.txt](MobileCLIP-model-terms.txt) | [Apple 원본 LICENSE_MODELS](https://github.com/apple-aiml-research/ml-mobileclip/blob/main/LICENSE_MODELS). 소프트웨어 MIT와 구분합니다. |
| [Lightwheel-CC-BY-NC-4.0.txt](Lightwheel-CC-BY-NC-4.0.txt) | [Lightwheel 원본 LICENSE](https://github.com/LightwheelAI/Lightwheel-simready-asset/blob/main/LICENSE). |
| [RBY1-SDK-Apache-2.0.txt](RBY1-SDK-Apache-2.0.txt) | [RBY1 SDK v0.10.0 LICENSE](https://github.com/RainbowRobotics/rby1-sdk/blob/v0.10.0/LICENSE). 원본 전문 그대로. |
| [RBY1-SDK-NOTICE.txt](RBY1-SDK-NOTICE.txt) | [RBY1 SDK v0.10.0 NOTICE](https://github.com/RainbowRobotics/rby1-sdk/blob/v0.10.0/NOTICE). 하위 라이브러리 고지 포함. |
| [Ollama-MIT.txt](Ollama-MIT.txt) | [Ollama 원본 LICENSE](https://github.com/ollama/ollama/blob/main/LICENSE). 모델 라이선스와 구분합니다. |
| [Gemma-NOTICE.txt](Gemma-NOTICE.txt) | [Gemma Terms of Use §3.1](https://gemma.ai/resources/terms/)의 모델 파일 재배포 고지. 약관 사본·사용 제한 등 다른 요건을 대체하지 않습니다. |
| [Tesollo 원본 LICENSE](../assets/grippers/dg3f_b/source/LICENSE) | 원래 위치와 내용을 그대로 유지한 BSD-3-Clause. |
| [Tesollo-BSD-3-Clause.txt](Tesollo-BSD-3-Clause.txt) | ROS 2 설치본에도 포함하기 위한 위 원본의 동일한 사본. |

원문 확인일은 2026-12-11입니다. 버전이 고정되지 않은 외부 배포본은
실제로 내려받은 버전의 조건도 확인해야 합니다.
설치한 라이브러리 전체의 LICENSE·NOTICE는 각 배포본에도 유지합니다.
프로젝트 ROS 2 설치본에는 이 고지와 라이선스 원문이 `share/<package>/licenses/`에 함께 설치됩니다.
