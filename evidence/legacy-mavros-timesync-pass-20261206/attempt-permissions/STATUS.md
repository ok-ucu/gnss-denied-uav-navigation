# Ізольований MAVROS TIMESYNC · FAIL підготовки

Виконано один погоджений виклик check_timesync.sh на чистому 4d12cbbdee58192d2fb886992c558ee764ca3cc1. Docker запустив образ sha256:eeba41819880d63018915092d383c5fc6d0a327ec7d230ebe349669975685aaf з NetworkMode=none.

Перша відмова: mkdir: cannot create directory ‘/evidence/results’: Permission denied. Штатний скрипт намагається створити цей каталог перед source ROS Jazzy, source overlay і запуском MAVROS. Діагностичний exit 1, launcher exit 1. MAVROS і ROS 2 startup, топіки, TIMESYNC cases, стан вузла та завершення MAVROS залишаються NOT TESTED. Зовнішній cleanup PASS: PID 0, Running=false, no OOM, docker rm успішний, подальший inspect повернув No such object. Повтору не було.

Для окремого наступного запуску потрібен новий записуваний output mount для ефективного UID/GID контейнера. Цього разу права доступу не змінювалися. Phase 1 HOLD.
