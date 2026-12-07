# Залежності transport image `eeba418…` для E3 clock-only

Перелік отримано статичним розбором імпортів `phase1_transport.py` і `clock_only_route.py` на коміті `caaa305`. Враховано лише шлях clock-only: без `--simulation-vision-permit` і без flight. Наживо в образі цей перелік не перевірявся.

## Python-модулі з репозиторію (через `/opt/integration`, RO mount)

Імпортуються на рівні модуля: `phase1_transport`, `clock_only_route`, `physics_clock_mapping`, `navigation_clock`, `navigation_lifecycle`, `navigation_egress`, `navigation_store`, `mavros_epoch`, `reset_safety`, `skip_log`, `stage_timing`, `vio_adapter`, `vio_frame_bridge`, `vio_latency_contract`. Окремо завантажується кодек `mavros_live_runs/20261108/mavlink_v20.py`.

Жоден із них не імпортує на рівні модуля сторонніх пакетів. `numpy`, `cv2` і `pymavlink` потрібні лише у vision/flight-гілках, тож для E3 вони не обов'язкові.

## Сторонні пакети, які потрібні під час роботи `main()`

| Пакет | ROS 2 Jazzy deb |
|---|---|
| `rclpy` (+ `rclpy.qos`, `rclpy.parameter`) | `ros-jazzy-rclpy` |
| `nav_msgs.msg.Odometry` | `ros-jazzy-nav-msgs` |
| `std_msgs.msg.String` | `ros-jazzy-std-msgs` |
| `rosgraph_msgs.msg.Clock` | `ros-jazzy-rosgraph-msgs` |
| `geometry_msgs.msg.PoseWithCovarianceStamped`, `TwistWithCovarianceStamped` | `ros-jazzy-geometry-msgs` |
| `mavros_msgs.msg.TimesyncStatus` | `mavros_msgs` 2.16.0, вже є в образі (`ros-versions.json` кандидата) |
| `fastcrc` | необов'язковий: кодек має fallback |

Інші вимоги:
- Python 3 (в образі Jazzy це 3.12).
- `bash`, `cat`, `awk`, `sort`, `sha256sum`, `stat` (coreutils): ними gate атестує overlay.
- MAVROS 2.16.0 і overlay `/tmp/patch_install` (mount із кандидата). Це вже доведено TIMESYNC replay.

Для physics-контейнера потрібен `ros-jazzy-ros-gz-bridge` (`parameter_bridge` для `/clock`). V9 його вже використовував в образі `1653eb32…`.

## Перевірка до запуску (без старту сервісів)

```bash
docker run --rm --network none -v "$PWD/integration:/opt/integration:ro" -e PYTHONPATH=/opt/integration \
  sha256:eeba41819880d63018915092d383c5fc6d0a327ec7d230ebe349669975685aaf bash -lc \
  'source /opt/ros/jazzy/setup.bash; python3 -B -c "import rclpy, rclpy.qos, rclpy.parameter, nav_msgs.msg, std_msgs.msg, rosgraph_msgs.msg, geometry_msgs.msg, mavros_msgs.msg, phase1_transport, clock_only_route; print(\"transport imports OK\")"; command -v awk sha256sum stat'
```

`run_e3_r1.py` виконує цю саму перевірку (`transport-imports`) після `compose up`. Якщо модулів бракує, gate повертає BLOCKED до старту MAVROS.
