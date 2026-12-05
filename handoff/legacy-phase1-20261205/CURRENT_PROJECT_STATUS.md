# Поточний стан

| Етап | Статус | Доказ |
|---|---|---|
| Автономна сцена Gazebo → ROS 2 | PASS | Gazebo Harmonic, NVIDIA EGL/Ogre і ROS Jazzy. Камера 605, IMU 3 995, clock 19 967 за 20 с. |
| Legacy Gazebo + SITL, DISARMED source-only | COMPLETE | Startup і cleanup PASS, heartbeat 5/4, exit 0 на `1fb0afd…`. |
| ROS Jazzy bootstrap і shutdown приймача | PASS у наступних runtime спостереженнях | vioprobe2 пройшов bootstrap; незалежний приймач exit 0 у vioprobe3 і vioprobe4. |
| Reaping | PASS у vioprobe4 | Docker init PID 1, усі чотири owned groups завершено з exit 0, фінальний snapshot без zombie та членів груп. |
| VIO source validation | FAIL | vioprobe4: 58/62. За 60,002 с прийнято 240/240 із точним збігом timestamps та порядку. Worker fault зупинив подальші публікації. |
| MAVROS transport | BLOCKED окремим ревю | Потрібен допуск конкретного amd64 firmware/image/overlay й транспортні перевірки. Історичний transport pin недоступний. |
| Phase 1 | HOLD | Forwarding, ExternalNav fusion, польоти та апаратна готовність поза виконаними перевірками. |
