# Candidate

Байтовий overlay 22 файлів на `48856211a535a7a46e340b032a9aaf0d085a48bb`, без candidate commit. Середовище і команди однакові з baseline. Запущено `test_isolated_imu`, `test_vio_backlog`, `test_vio_sensor_capture`, `test_vio_source_probe`, `test_source_runtime`, `test_runtime_gc`, `test_vio_quality_gate`, `test_stage_latency`, а також `test_heartbeat_witness`, `test_ros_source_bootstrap`, `test_source_cleanup`.

| Група | Run | PASS | FAIL | ERROR | SKIP | Exit |
|---|---:|---:|---:|---:|---:|---:|
| Вісім архівних модулів + witness, ROS bootstrap, cleanup | 179 | 178 | 1 | 0 | 0 | 1 |
| Вісім суміжних офлайн-модулів | 80 | 79 | 0 | 0 | 1 | 0 |
| Разом | 259 | 257 | 1 | 0 | 1 | |

Суміжні модулі: `test_vio_flow_consistency`, `test_vio_latency_contract`, `test_vio_frame_bridge`, `test_adapter`, `test_covariance_experiment`, `test_odom_continuity`, `test_runtime_candidate`, `test_reset_safety`. Skip той самий: відсутній pymavlink. Всі архівні модулі пройшли свої unit-тести. Окремі мікротести відтворили дві некоректні поведінки; їхній exit 0 підтверджує відтворення дефектів, не PASS кандидата.

Всі архівні Python-файли компілюються, shell syntax PASS, 10 production-модулів імпортуються. Ширший повний discover не запускався. Додаткову вибірку обмежили модулями з перевіреним офлайн scope. Жодного запуску Gazebo, SITL, VIO runtime, MAVROS або Pi. [Основний журнал](candidate.log) · [Додатковий журнал, імпорти й мікротести](candidate-extra.log).
