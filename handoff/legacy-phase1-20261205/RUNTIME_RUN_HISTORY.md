# Runtime прогони

| Run | Source | Результат | Доказ |
|---|---|---|---|
| Автономний Gazebo → ROS 2, перший і retry | `17138b1` | Перший exit 1 через визначення ROS type. Retry з явним типом exit 0 і три доставки. | [Журнали](evidence/legacy-simulation-bringup-20261204/) |
| Пасивна continuity, 20 с | `17138b1` | 605 камера, 3 995 IMU, 19 967 clock. Clock мав сім інтервалів 2 мс. | [Журнали й CSV](evidence/legacy-simulation-blockers-20261204/) |
| `20261204-sourceonly1` | `1fb0afd` | Startup/cleanup PASS, heartbeat 5/4, exit 0. | [Докази](evidence/legacy-source-runtime-20261204/) |
| `20261205-vioprobe1` | `1fb0afd` | Startup/cleanup PASS. ROS bootstrap exit 1 до OFF/ON/OFF. `SOURCE_RESULT.json` відсутній. | [Докази](evidence/legacy-vio-source-validation-20261205/) |
| `20261205-vioprobe2` | `b71c118` | 287/287; 61/62, FAIL внутрішнього shutdown. | [SOURCE_RESULT.json](evidence/legacy-vio-ros-bootstrap-validation-20261205/evidence/source-probe/SOURCE_RESULT.json) |
| `20261205-vioprobe3` | `13906d3` | 313/313; 61/62, FAIL через zombie-only PGID. | [SOURCE_RESULT.json](evidence/legacy-vio-cleanup-validation-20261205/evidence/source-probe/SOURCE_RESULT.json) |
| `20261205-vioprobe4` | `13867c4` | 240/240; 58/62, cleanup PASS, IMU worker fault і обидві прогалини ~6,816 с. | [SOURCE_RESULT.json](evidence/legacy-vio-orphan-reaping-validation-20261205/evidence/source-probe/SOURCE_RESULT.json) |
