# SAM3 Unity Contributions

3인 팀 프로젝트 SAM3의 Unity 클라이언트 발췌본입니다. 오성영이 맡은 XR 화면, 드론 연동과 실기기 검증을 소개합니다.

[프로젝트 설명과 시연 영상](https://ohsungyoung-game.netlify.app/#sam3)

![SAM3](https://ohsungyoung-game.netlify.app/assets/sam3-poster.jpg)

## 본인 담당 범위

- 2026.07.13~2026.08.31 · Team VOXEL 3인 팀 프로젝트
- Unity 기반 XR UI, 실제 Tello 드론과 XR 장비의 연결 및 비행 안정 기능
- C#으로 Unity 클라이언트와 Python 게이트웨이의 연결 구현
- Unity에서 보낸 제어 명령을 Tello 실기기의 동작과 대조하고, 수신한 영상과 상태가 화면에 표시되는지 확인
- 기능과 동작 조건을 정리하고 구현에 Codex를 활용했으며, Tello와 Quest 3에서 동작을 검증

팀은 가상융합기술 아카데미 제5기 융합프로젝트 1위로 부총리 겸 과학기술정보통신부 장관상을 수상했습니다. 이 수상은 팀 성과이며, 본인 담당 범위와 구분합니다.

## Unity 클라이언트 코드 예시

| 기능 | 코드 |
| --- | --- |
| XR 조종 입력 | [XrMode2ControlInput.cs](UnityClient/Assets/StrikerPC/Scripts/Control/XrMode2ControlInput.cs) |
| 조종 상태와 연결 흐름 | [TelloControlOrchestrator.cs](UnityClient/Assets/StrikerPC/Scripts/Control/TelloControlOrchestrator.cs) |
| 드론 상태 수신 | [TelloStateReceiver.cs](UnityClient/Assets/StrikerPC/Scripts/State/TelloStateReceiver.cs) |
| 조종 화면 상태 표시 | [TelloTelemetryHud.cs](UnityClient/Assets/StrikerPC/Scripts/State/TelloTelemetryHud.cs) |
| XR UI 배치 | [XrHudLayout.cs](UnityClient/Assets/StrikerPC/Scripts/XR/XrHudLayout.cs) |

Unity 클라이언트는 조종 입력을 게이트웨이에 전달하고 수신한 드론 상태와 영상을 화면에 표시합니다.

## 공개 범위

현재 공개본은 팀 프로젝트의 Unity 클라이언트 소스 발췌본입니다. 위 표에는 담당한 기능을 설명하는 코드 예시를 모았습니다. Python 게이트웨이 코드는 현재 브랜치에서 제외했습니다. 개별 파일의 작성자는 확인된 기여 범위와 구분합니다.

## 환경과 검증 범위

Unity 클라이언트는 Unity 6, C#, OpenXR 환경에서 사용했습니다. 코드 일부는 XR Interaction Toolkit, Input System, LiveKit 등 원본 패키지와 외부 시스템에 의존합니다. 전체 시스템을 실행하려면 원본 프로젝트 설정과 Inspector 연결, 게이트웨이 실행 환경이 필요합니다.

실기기 검증은 팀 프로젝트 실행 환경에서 진행했습니다. 공개본의 파일별 원본 SHA와 이번 공개 범위 변경 사항은 [PUBLICATION_MANIFEST.json](PUBLICATION_MANIFEST.json)에 기록했습니다.

## 이용 범위

코드 열람과 개인 담당 기능의 기술 평가를 위한 자료입니다. 팀 전체 코드에 대한 재사용 권한이나 별도 오픈소스 라이선스를 부여하지 않습니다. 외부 시스템과 라이브러리는 각 원 저작자의 권리를 따릅니다.
