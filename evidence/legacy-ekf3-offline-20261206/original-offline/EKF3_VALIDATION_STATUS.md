# Поточний статус EKF3 · Phase 1 HOLD

Source 53af62d2ab18964b43306c181766287ddccef1ec, tree a85f34b895d3fd2968d2bae0a87ffa97f2bfc53c. Чиста гілка fix/legacy-mavros-jazzy-bootstrap. Поточна незалежна офлайн-валідація 112 PASS, 0 FAIL, 1 SKIP (30 успішних subtests). Перевірка поточного integrated fusion — NOT TESTED.

| Рівень | Доказ |
|---|---|
| VIO source publication / local ROS reception | 310/310 у DISARMED V9 на 4d12cbb; forwarding false |
| TIMESYNC / MAVROS | 7/7 synthetic loopback на 53af62d; 5 мс максимум; expected negative FAIL; без FCU |
| EKF3 активний у V9 SITL | 1990 XKF3, 1990 XKF4, 199 XKV1, повідомлення AHRS: EKF3 active. GPS XY, VISO_TYPE=0, VISP/VISV 0/0 |
| Поточне приймання ExtNav у FCU, estimator acceptance, fusion | NOT TESTED |
| Історичне ExternalNav aiding | Є BIN-backed докази на інших історичних сценаріях. Див. EKF3_EXISTING_FUSION_EVIDENCE.md |
| Точність навігації поточного fusion, hardware, flight readiness | NOT TESTED |

Штатний export V9 BIN: 473 GPS, 5024 IMU, 1005 attitude. TimeUS у домені FCU, camera_synchronized=false. GPS є SITL-даними. 472 записи з fix 6 самі по собі не дають незалежного GT.
