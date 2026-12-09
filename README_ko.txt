LIMO Manager 장애물 통과 후 복귀 패치

변경 파일: raceline/Raceline-Optimization/path_mode_manager.py

- LOCAL 진입 시 회피 대상으로 탐지한 장애물의 좌표와 Global Path 상 진행거리를 기록합니다.
- 장애물 지점 + 0.40m를 실제 진행한 뒤에만 GLOBAL로 복귀할 수 있습니다.
- 복귀 시 로봇->Global Path 연결 구간과 이후 1.0m 구간을 정적 지도와 LiDAR로 다시 검사합니다.
- Global Path 근접 + 기존 연속 clear 조건도 유지합니다.
- 안전 경로가 없거나 센서/경로가 불확실하면 STOP합니다.
- Global 0.3m/s, Local 0.08m/s 설정을 유지할 수 있습니다.

주의: 자동 완주 검증은 하지 않았습니다. 최초 적용 후 Gazebo 일시정지 상태에서 코드/경로를 확인하고 장애물 근처에서는 저속 테스트 바랍니다.
기존 Manager를 종료하고 교체해야 합니다. Local follower는 검증 경로 토픽 /limo/validated_local_path 를 구독하도록 유지하세요.
