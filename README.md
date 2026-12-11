# Doosan_Rokey_Bootcamp2

## Isaac Sim 5.1 단일 로봇 주행 시험

Standalone 스크립트는 기본 로봇 USD를 참조하는 별도 테스트 월드를 생성합니다.
바퀴 원통 충돌체를 테스트 월드에서 비활성화하고, 바퀴마다 자유 회전하는
PhysX 롤러 12개를 추가합니다. 롤러 형상과 45° 배치, 마찰, 드라이브 값은
테스트 모델의 파라미터입니다. 바퀴의 반지름, 중심과 축은 에셋에서 확인했습니다.

기존 GUI에서 Clock을 발행 중이면 시뮬레이션을 정지한 뒤 실행합니다.
같은 ROS 환경에서 별도의 Clock 발행자가 감지되면 스크립트가 종료됩니다.
구동만 수동 시험할 때는 `--no-clock`으로 Standalone의 Clock 및 센서 발행을 끌 수 있습니다.

```bash
cd ~/Nav2pjt/ridgeback_ws
isaac_root="$HOME/isaacsim"
env -u PYTHONPATH \
  LD_LIBRARY_PATH="$isaac_root/exts/isaacsim.ros2.bridge/jazzy/lib${LD_LIBRARY_PATH:+:$LD_LIBRARY_PATH}" \
  "$isaac_root/python.sh" -u tools/ridgeback_drive_sim.py --headless --self-test
```

자동 시험은 ROS 2로 Twist를 발행하고 PhysX 차체 변위, Yaw, 각 바퀴의 회전
부호, 정지 후 속도를 확인합니다. Peak/RMS Pitch와 바퀴 기반 속도와 차체
속도의 차이도 기록합니다. 이 속도 차이는 접촉점에서 직접 측정한 미끄럼률과 구분합니다.
다른 에셋은 `--asset /절대경로/로봇.usd --urdf /절대경로/로봇.urdf`로
지정할 수 있습니다. 기본 에셋의 합성 구조는 다음 명령으로 검사합니다.

```bash
~/isaacsim/python.sh -u tools/audit_ridgeback_usd.py \
  ~/Downloads/ridgeback_ur10e_builder/ridgeback_ur10e_2f140.usd
```

수동 시험은 첫 명령에서 `--headless --self-test`를 빼고 시작합니다.
별도 터미널에서 기존 Jazzy 통신 설정으로 다음 명령을 실행합니다.

```bash
source /opt/ros/jazzy/setup.bash
ros2 topic info /r01/cmd_vel
ros2 topic echo /clock --once
ros2 topic pub -r 20 /r01/cmd_vel geometry_msgs/msg/Twist '{linear: {x: 0.12}}'
```

Ctrl+C로 발행을 중단하면 마지막 수신 후 0.35초에 Watchdog 감속이 시작됩니다.
Twist의 `linear.x`는 전후, `linear.y`는 좌우, `angular.z`는 회전입니다.
양수는 각각 전진, 좌측, 반시계 회전이며 단위는 m/s와 rad/s입니다.
정지 명령 자체를 시험하려면 `ros2 topic pub --once /r01/cmd_vel geometry_msgs/msg/Twist '{}'`를
사용합니다.

## r01 센서 및 재시작 시험

위 자동 시험 명령에 `--scan-fixture`를 추가하면 바닥 외에 앞쪽과 좌측
시험 벽 두 개가 생깁니다. GUI를 열어 자동 시험을 실행하려면
`--headless`만 뺍니다. 시험 마지막에는 주행 중 Isaac 타임라인을 두 차례
Stop → Play로 전환하고, Stop 중 보낸 Twist로 재출발하지 않는지 확인합니다.

| 토픽 | 시뮬레이션 기준 발행 주기 | Frame ID |
|---|---:|---|
| `/r01/scan` | 10 Hz | `r01/laser` |
| `/r01/imu/data` | 최대 60 Hz | `r01/imu_link` |
| `/r01/odom` | 30 Hz | `r01/odom` → `r01/base_link` |
| `/r01/ground_truth/odom` | 30 Hz | `r01/sim_world` → `r01/base_link` |

LiDAR는 차체 전면에서 180° 평면의 PhysX 충돌체를 동시에 측정합니다.
로봇 자체가 가린 빔은 거리 미상(`NaN`)으로 발행하며, 시험 로그에 가림 각도와
충돌체를 기록합니다.
IMU는 기존 `imu_link`에 차체 축과 동일한 방향으로 장착합니다.
`/tf_static`에는 센서 장착 변환 두 개를 발행합니다.
Wheel Odometry는 바퀴 4개의 실제 관절 속도로 평면 속도를 구하고 적분합니다.
Ground Truth는 별도의 PhysX 차체 상태입니다. Wheel Odometry의 covariance는
시운전용 보수적 가정이고, IMU covariance의 0은 ROS 규약상 미상입니다.
실제 융합 전 바퀴 오차와 IMU 잡음을 계측해 covariance를 보정해야 합니다.

ROS 2 터미널 두 개에서 각각 다음 명령을 실행합니다.

```bash
source /opt/ros/jazzy/setup.bash
source ~/Nav2pjt/ridgeback_ws/install/local_setup.bash
ros2 run ridgeback_navigation sensor_monitor_node --ros-args -p use_sim_time:=true
```

```bash
source /opt/ros/jazzy/setup.bash
source ~/Nav2pjt/ridgeback_ws/install/local_setup.bash
ros2 run ridgeback_navigation pitch_monitor_node --ros-args -p use_sim_time:=true
```

## 정비소 월드 좌표·각도 정차 시연

별도 테스트 스테이지에 `environment_setting.usd`를 합성하고 원본의 바닥과
설비 충돌체를 사용합니다. `--spawn`과 반복 가능한 `--goal` 인자는 각각
월드 좌표 X, Y와 Yaw(라디안)를 받습니다. 시연은 PhysX 차체 자세를 피드백으로
받아 기존 `/r01/cmd_vel`로 이동합니다. 직선 구간은 출발 전에 월드 바닥과
설비 충돌체의 경계로 검사합니다. Nav2 경로 계획과 지도 기반 위치 추정은
별도의 통합 시험이 필요합니다.

```bash
cd ~/Nav2pjt/ridgeback_ws
isaac_root="$HOME/isaacsim"
env -u PYTHONPATH \
  LD_LIBRARY_PATH="$isaac_root/exts/isaacsim.ros2.bridge/jazzy/lib${LD_LIBRARY_PATH:+:$LD_LIBRARY_PATH}" \
  "$isaac_root/python.sh" -u tools/ridgeback_drive_sim.py \
  --environment environment_setting.usd --spawn 0 -4 0 \
  --goal 0.8 -4 1.570796 --goal 0 -4 0 --goal 0.8 -4 1.570796 \
  --goal 0.8 -4 -1.570796 --csv /tmp/r01-garage-verified.csv
```

`GOAL_RESULT`에 정차 후 실제 좌표, Yaw, 위치·각도 오차, 잔류 속도와 최대
Pitch를 출력합니다. CSV에는 주행 중 위치와 속도 표본을 기록합니다.
`--headless`를 붙이면 GUI 없이 동일한 시험을 실행합니다.
