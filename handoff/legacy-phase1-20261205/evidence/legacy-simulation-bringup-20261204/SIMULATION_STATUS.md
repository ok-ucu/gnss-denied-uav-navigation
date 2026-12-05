# Legacy simulation bring-up · 2026-12-04

**PASS для пасивної сцени Gazebo → ROS 2 у повторному прогоні. Phase 1 HOLD.**

| Компонент | Статус | Фактичний результат |
|---|---|---|
| Gazebo Harmonic 8.15.0, headless Ogre 2 | PASS | Документований `camera_world.sdf` завантажився. Ogre зафіксував NVIDIA Corporation, Quadro T2000 with Max-Q Design та OpenGL 4.5. Окрема surfaceless EGL-діагностика підтвердила EGL 1.5 та OpenGL 4.6. |
| ROS 2 Jazzy та `ros_gz_bridge` | PASS | Стартували три односторонні мости. Docker `network=none`, порти не опубліковано. |
| Камера, IMU та симуляційний час | PASS | Повторний ROS-приймач фактично одержав по одному повідомленню з `/camera/image_raw`, `/imu` та `/clock`. Значення sim timestamps: 3.928 s, 6.895 s, 9.894 s. Перевірено доставку і заголовки. Частоти, payload і синхронізація NOT TESTED. |
| ArduPilot SITL runtime та зв’язок з Gazebo | BLOCKED | Для guarded source run `integration/LINUX_GPU_HANDOFF.md` і `integration/VIO_SOURCE_PROBE.md` вимагають окремо переданий точний `PHASE1_SOURCE_SHA`. Наявний `f2afe82…` ідентифікує базу кандидата. Чинна гілка checkout `fix/codex-repository-repair` та локальний remote-tracking SHA не встановлюють дозволену source-ревізію. SITL не стартував. |
| SITL-образ | PASS, лише artifact check | Linux amd64, pinned ArduPilot `9279df6191a772c098b2e4797c95ac954f258d88`. Вивід `/opt/phase1/arducopter: OK` і наявний parser receipt `[  PASSED  ] 5 tests.`. Бінарник і тести заново не запускалися. |
| MAVROS / штатний recorder та FCU-моніторинг | BLOCKED / NOT TESTED | `Error response from daemon: No such image: gnss-mavros-isolated:jazzy-2.16.0`. Інтеграційні інструменти залежать від guarded runtime і його артефактів. Виконано локальне ROS-спостереження, без штатного запису датасету. |

## Відхилення та завершення

Перший контейнер працював близько 9.7 с і завершився з кодом 1. Gazebo та міст працювали, `/clock` пройшов. Для камери й IMU окремий `ros2 topic echo` повернув `Could not determine the type for the passed topic`, хоча попередній список містив обидва топіки. У новому контейнері повторили ту саму пасивну пробу з явними ROS-типами. Пройшли всі три доставки. Це підтверджує роботу тракту за умов повтору.

Другий контейнер працював близько 14.8 с і завершився з кодом 0. Gazebo і міст штатно обробили SIGINT та обидва завершилися з кодом 0 у двох прогонах. OOM не зафіксовано. Пікова пам’ять cgroup становила 440160256 і 257826816 bytes відповідно. Загальна VRAM GPU у кожному знімку наприкінці проби становила 157 MiB. Це точковий знімок, а peak VRAM не вимірювали.

У сирих журналах збережено відсутність preferred IP у Gazebo Transport з переходом на loopback, deprecation `ROS_LOCALHOST_ONLY`, `eglinfo: eglInitialize failed` для X11 і повідомлення Ogre про недоступний X display для GLX. У headless запуску surfaceless EGL та NVIDIA Ogre працювали. Початкові sandbox-відмови Docker socket і NVIDIA зафіксовано окремо. Фактичний запуск виконано після дозволу доступу до Docker без змін прав socket.

## Ідентичність і допуск

Пасивний світ взято побайтово з чистого legacy HEAD `17138b18946199a5120456329e24fdfa8c32be01`, SHA-256 `d82b84f3b9898a09a598ec5973fcdf9c2227c6b350ede1562abd5ae8f34fcbc0`. Це автономна сцена з розділу Gazebo/ROS у `gazebo/DEMO_GUIDE.md`. Світ інтеграційного стенда `patched_c_world.sdf` має іншу зафіксовану ідентичність та у цьому запуску не використовувався. Кандидатні зміни не застосовувалися.

Перехід до guarded source runtime потребує повного SHA з погодженого handoff. Штатний parent зберігає вимоги щодо Linux amd64 і NVIDIA EGL, pinned VIO export, provenance firmware і моделі, власності контейнерів, ізоляції, фактичного Ogre renderer, expected-source DISARMED heartbeat і source preflight. Повний transport має окремий pinned firmware admission і вимоги до MAVROS/TIMESYNC. Ідентичності або approval records не змінювалися.

Журнали першого запуску лежать у корені пакета, пройденого повтору у `retry-explicit-types/`. Команди наведено в `commands.txt`. Орієнтуйтеся на `container-status.log` і `shutdown.log` для exit codes.
