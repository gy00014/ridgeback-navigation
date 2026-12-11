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

## 0.5차 r01 Nav2 검증

이 절차의 제어 위치는 Wheel Odometry와 IMU를 융합한 EKF와
AMCL의 LiDAR 위치 추정에서 얻습니다. 앞 절의 `--goal` PhysX 시연은
0.5차 Nav2 검증에서 사용하지 않습니다. Ground Truth는 시험 수집기에서
실제 이동 결과의 위치·속도·Yaw 오차를 계산하는 데 사용합니다.

### 계측과 실행

1. 빈 시험 월드에서 아래 standalone 명령의 `--environment`, `--spawn`,
   `--calibration`, `--export-map`을 생략하여 실행합니다.
2. 별도 Jazzy 터미널에서 `python3 tools/r01_calibrate.py /tmp/r01-05`를
   실행합니다. 기본 3회씩 7개 조작을 수행하고 두 오도메트리를 같은
   타임스탬프로 맞춰 `calibration.json`과 CSV를 저장합니다.
3. 빈 월드를 종료하고, 아래 명령으로 정비소 월드를 실행합니다.

```bash
cd ~/Nav2pjt/ridgeback_ws
isaac_root="$HOME/isaacsim"
env -u PYTHONPATH \
  LD_LIBRARY_PATH="$isaac_root/exts/isaacsim.ros2.bridge/jazzy/lib${LD_LIBRARY_PATH:+:$LD_LIBRARY_PATH}" \
  "$isaac_root/python.sh" -u tools/ridgeback_drive_sim.py --headless \
  --environment environment_setting.usd --spawn 0 -4 0 \
  --export-map /tmp/r01-05/garage.yaml --calibration /tmp/r01-05/calibration.json
```

다른 터미널에서 빌드 및 실행합니다.

```bash
cd ~/Nav2pjt/ridgeback_ws
source /opt/ros/jazzy/setup.bash
colcon build --symlink-install --packages-select ridgeback_navigation
source install/local_setup.bash
ros2 launch ridgeback_navigation r01_validation.launch.py map:=/tmp/r01-05/garage.yaml
```

EKF는 `r01/odom → r01/base_link`, AMCL은 `map → r01/odom`을
발행합니다. 속도 경로는 MPPI → Velocity Smoother → Collision Monitor →
`/r01/cmd_vel`입니다. 재현 시험의 초기 자세 `(0, -4, 0)`은 시뮬레이터
스폰과 AMCL 초기값에 함께 적용합니다. 정비소 지도는 정적 USD 충돌체의
평면 투영으로 생성합니다. 180° 스캔의 후방 사각은 남아 있습니다.

`tools/r01_nav_trials.py <시험 JSON> <결과 디렉터리>`에서 `goal`은
`NavigateToPose`로 계획과 스무딩을 수행하고, `path`는 지정 경로를
`FollowPath`로 추종합니다. JSON 값은
`["goal", [x, y, yaw], []]` 또는
`["path", [x, y, yaw], [[x0,y0,yaw0], ...]]`입니다.
도착 여부는 액션 결과와 독립 Ground Truth의 2 cm·2°·잔류 속도 조건
1초 유지를 모두 확인하여 평가합니다. 가속도와 Jerk는 0.10초 간격으로
재표본화한 차체 속도를 유한차분한 값입니다.

### 시험 묶음과 결과 파일

```bash
python3 tools/r01_scenarios.py /tmp/r01-05/repeat.json --suite repeat
bash tools/r01_run_validation.sh /tmp/r01-05/calibration.json \
  /tmp/r01-05/repeat.json /tmp/r01-05/repeat
python3 tools/r01_report.py /tmp/r01-05/repeat /tmp/r01-05/repeat.json --prefix repeat_
```

- `repeat`은 같은 목표 10회와 각 접근 전 시작 위치 이동을 기록합니다.
  실제 시작 자세는 CSV의 첫 표본에서 확인할 수 있습니다.
- `curves`는 직선, 원호, S자, 대각선, 좌우 이동, 곡선 뒤 직선과 회전을
  시험합니다. `obstacle`은 `R01_OBSTACLE=true`로 별도 장애물 시험 월드를
  합성해 점유 목표 거절과 장애물 뒤 목표를 각각 요청합니다.
- `R01_PRECISION=true R01_MAP_RESOLUTION=0.025`는 Nav2 접근 후 TF와
  필터 오도메트리로 미세 정렬하는 선택 구성입니다. 두 단계의 명령은 한
  발행자가 선택하고 Velocity Smoother와 Collision Monitor를 공통으로
  거칩니다. 미세 정렬 최대 시간은 16초이며 자동 재시도는 0회입니다.
  이 구성은 차체에 가려진 빔을 제외한 360° 시뮬레이션 스캔을 사용합니다.
  `R01_SCAN_REFINE=true`는 미세 정렬에서만 LiDAR 끝점과 정적 지도
  경계를 정합합니다. AMCL 기준 자세와 가까운 범위에서만 보정하고,
  정합이 모호하거나 시각이 유효하지 않으면 정지 후 실패를 반환합니다.
- `trials.json`은 액션 상태와 실측 성공을 별도로 남깁니다.
  `statistics.json`은 평균, 표본 표준편차, RMSE, 최대값과 성공률을 담습니다.
  `validation.png`에서 참조 경로와 실제 경로, 속도, 정차 편차를 확인합니다.
  충돌 수는 바닥·자체 접촉을 제외한 새 PhysX 접촉 쌍으로 집계합니다.

### 0.5차 위치 추정 기준값

빈 월드 21회 계측에서 동일 타임스탬프 표본 2,079개를 수집했습니다.
Wheel Odometry 속도 RMSE는 Vx 0.01730 m/s, Vy 0.02138 m/s,
Wz 0.03593 rad/s였습니다. 위치 RMSE는 국소 X 0.00858 m, Y 0.02112 m,
Yaw 1.12°였습니다. 횡이동 정차 시 위치 오차 평균은 좌측 0.0622 m,
우측 0.0555 m였습니다. 각 속도 RMSE의 제곱을 EKF가 사용하는 입력
메시지의 분산에 적용했습니다. IMU Wz는 실제 잔차 분산과
`1e-6 (rad/s)^2` 중 큰 값을 사용합니다.

### 정비소 반복 검증 결과와 트러블슈팅

| 실측 항목 | 동일 목표 10회 결과 |
|---|---:|
| Nav2 액션 성공 / 물리 정차 기준 충족 | 1/10 / **0/10** |
| 위치 오차 평균 / 표준편차 / RMSE / 최대 | 0.1541 / 0.1278 / 0.1961 / 0.3586 m |
| 각도 오차 평균 / 표준편차 / RMSE / 최대 | 3.04° / 3.87° / 4.77° / 12.38° |
| 정차점 분포 표준편차 X / Y / Yaw | 0.0487 m / 0.1548 m / 4.88° |
| 구간별 경로 추종 RMSE 평균 / 전체 최대 이탈 | 0.1392 / 0.4144 m |
| 최대 가속도 / 감속도 / Jerk | 0.600 m/s² / 0.484 m/s² / 11.216 m/s³ |
| 최대 Peak Pitch / 구간별 최대 RMS Pitch / 최대 Pitch Rate | 0.255° / 0.108° / 9.54°/s |
| 최대 정지 잔류 평면 속도 / 회전 속도 / 정차 뒤 변위 | 0.00569 m/s / 0.00739 rad/s / 0.00238 m |
| 신규 장애물 접촉 / 1초 연속 정차 기준 충족 | 0 / 0회 |

목표는 `(0.65, -4.0, 0)`으로 고정했습니다. 접근 전 Nav2로 이동한
시작 자세에는 오차가 남아 있으므로 시작 위치의 실제 분포도 CSV에 포함합니다.
14초 시험 제한으로 취소한 목표가 포함됩니다. 정차 위치 편향은 목표와
정차점 평균의 거리로 **0.1214 m**이며, 위 X·Y 표준편차는 그 평균
주변의 산포입니다. [통계와 그래프](validation/r01_05/repeat/)

- 스무더가 기본 `base_link`를 조회하던 문제를 `r01/base_link`로
  변경해 경로 충돌 검사를 유지한 채 해결했습니다.
- 초기 0.60 m 목표 시험에서 MPPI → Smoother → Collision Monitor가
  유사한 속도를 전달했는데도 약 0.01 m/s 명령이 반복되어 실제 진행이
  작았습니다. MPPI GoalCritic 가중치를 7에서 22로, PathFollowCritic
  가중치를 5에서 20으로 조정한 뒤 반복 시험의 첫 동일 방향 접근에서
  약 0.62 m 실제 이동을 확인했습니다. 목표 거리와 시간 제한이 달라 이
  수치를 정차 정확도의 직접 전후 비교로 쓰기는 어렵습니다.
- 늦은 반복에서 실제 정차점 편차가 커졌습니다. 필터 오도메트리의 국소
  위치 RMSE 평균은 0.0405 m로, 전역 위치 추정까지 포함된 최종 오차와
  별도로 기록했습니다. 현재 데이터는 2 cm 정차 성능을 입증하지 않습니다.

앞서 지정 경로 시험 중 일부는 직전 시작점 복귀에 실패했습니다.
이 영향을 줄이기 위해 90° 원호와 S자는 각각 월드를 새로 시작해 시험했습니다.

| 지정 경로 | 경로 추종 RMSE | 최대 경로 이탈 | 최종 위치 / 방향 오차 | 결과 |
|---|---:|---:|---:|---|
| 직선 | 0.0060 m | 0.0165 m | 0.0578 m / 0.94° | 액션 성공, 정밀 정차 기준 미달 |
| 90° 원호, 새 월드 | 0.0277 m | 0.0688 m | 0.1151 m / 1.20° | 제한 시간 종료 후 정지 |
| S자, 새 월드 | 0.0733 m | 0.2534 m | 0.0986 m / 0.02° | 액션 실패 후 정지 |

두 독립 곡선 모두 장애물 접촉은 0건이었습니다. 90° 원호에서 Wheel
Odometry의 Yaw RMSE **1.61°**가 EKF에서 **0.69°**로 감소했지만,
같은 구간의 국소 위치 RMSE는 **0.0733 → 0.0773 m**였습니다.
S자의 국소 위치 RMSE는 **0.0717 → 0.0670 m**였습니다.
[직선과 연속 곡선 기록](validation/r01_05/curves/) ·
[독립 90° 원호](validation/r01_05/isolated_arc90/) ·
[독립 S자](validation/r01_05/isolated_s_curve/)

### 장애물과 미세 정렬

장애물 시험 전 실제 초기 자세를 검사합니다. 초기 시험의 임시 장애물
배치에서는 시작점이 약 1 m 이동해 있어 해당 시험을 기준 결과에서
제외했습니다. 장애물을 옮겨 재실행한 결과는 다음과 같습니다.

- 점유된 목표는 실패로 반환됐습니다. 요청 전후 차체 평면 변위는
  1 mm 미만이었고 장애물 접촉은 0건이었습니다.
- 우회 목표 `(3.4, -4, 0)`에서는 장애물 뒤의 `(3.189, -4.011)`까지
  통과했습니다. 접촉 0건, 경로 추종 RMSE 0.0780 m를 기록했습니다.
  목적지 오차 0.2114 m·15.64°에서 제한 시간이 지나 목표를 취소했고
  잔류 속도는 0.00362 m/s였습니다.
- TF 기반 미세 정렬은 도착 범위를 벗어나는 경우를 검출하고 정지했습니다.
  해당 실측 정차 위치 오차는 0.0712 m였습니다.
- 선택형 LiDAR 정합을 사용한 첫 시험에서는 일치 품질이 부족해 보정을
  중단했습니다. 재시험에서는 LiDAR 발행 시각에 대응하는 EKF TF가 아직
  들어오지 않아 종료됐습니다. 이후 스캔을 짧게 보관하고 조회 가능한 TF
  시각보다 늦은 샘플을 선택하지 않도록 수정했습니다.

[장애물 기록](validation/r01_05/obstacle/) ·
[TF 미세 정렬](validation/r01_05/precision_tf/) ·
[LiDAR 정합 시각 오류 기록](validation/r01_05/refine_retry/)

기존 `/r01/cmd_vel` 회귀 시험도 다시 실행했습니다. 전후·좌우·대각선,
양방향 회전, 명시적 정지와 Watchdog, Stop → Play 2회, 재시작 후 새
명령 입력이 통과했습니다. 좌우 횡이동량 **16.76 / 19.05 cm**,
대각선 방향 편차 **11.96°**, 최대 Pitch **0.216°**가 재현됐습니다.
이 시험에서는 기본 구동을 유지했고, 이 수치의 개선은 관측되지 않았습니다.
반복 Nav2 시험에서의 최대 Pitch는 **0.255°**였으며 주행 조건이 달라
직접적인 흔들림 개선율로 환산할 수 없습니다.
[기본 구동 회귀 로그](validation/r01_05/regression/drive_self_test.txt)
