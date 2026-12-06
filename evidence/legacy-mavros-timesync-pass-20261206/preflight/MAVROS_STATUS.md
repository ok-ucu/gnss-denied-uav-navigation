# Ізольований MAVROS · 2026-12-06

**Runtime BLOCKED · Phase 1 HOLD.** Обидва локальні linux/amd64 IDs підтверджено Docker inspect, збігаються з попереднім ревю. MAVROS 2.16.0 і SHA-256 TIMESYNC overlay 0439624d0179d51e9f1996e9defafffd8790881d31057caf4ce2787450b77f83 походять із попередньої статичної перевірки. Пакети повторно не інспектувалися.

Запропонований для ревю образ: gnss-p1-transport-amd64:fusion-build01, sha256:eeba41819880d63018915092d383c5fc6d0a327ec7d230ebe349669975685aaf. Він відповідає перевіреним статичним частинам amd64 контракту та придатний для розгляду як окремий replay-кандидат. Історичний pinned transport image sha256:acd5f652ca1e72744c6427ed63d7d0805412ead3b1b1da95f2a2f08dcbfa7698 відсутній. Його відсутність блокує історичний pinned transport і не перешкоджає окремому replay після вибору amd64 digest.

Відкрите рішення: власник проєкту або уповноважений reviewer має погодити точний digest вище для одного документованого check_timesync.sh на 4d12cbbdee58192d2fb886992c558ee764ca3cc1 у новому --network none контейнері із синтетичним loopback peer, без FCU/SITL/Gazebo. Попередній допуск V9 був лише source validation. Native-clock admission і transport forwarding є іншими етапами та не потрібні для цього replay.

MAVROS/ROS process startup, topics, overlay load і health/cleanup — NOT TESTED. Виконано лише read-only Docker inspections та перевірку документації. Runtime-команди не виконувались.
