# docs/readme-preview 작업 기록

## 2026-12-30 · 두 로봇의 Gazebo 복도 통행 기록

기존 소개에서 두 로봇의 통행 순서를 볼 수 없었다. 첫 화면에 Gazebo 시나리오 a 1회차를 약 6배속으로 재생하고 좌표, 관제 이벤트와 별도 관제 화면을 연결했다. 지도는 `src/part1_ui_dashboard/config/floor_plan.yaml`의 벽 12개, 위치와 거리는 `docs/part3/sim/data/a_trial1.csv`의 시뮬레이터 좌표 761행, 상태는 같은 폴더의 `a_trial1_aligned.md` 이벤트 20건을 사용했다. 점선은 전체 이동 기록, 실선은 해당 시점까지의 이동이다. `docs/part3/ui/screens/4o-160709.png`는 관제 화면 예시로 따로 연결했다. 실기 영상이나 새 시험 결과로 해석하지 않는다.

`README.md` 상단과 새 파일 `docs/part3/sim/corridor-replay.gif`을 함께 반영한다. 1080×440, 148프레임, 11.35초 반복. 이미지 전체 디코딩과 추가한 상대 경로를 확인했다.
