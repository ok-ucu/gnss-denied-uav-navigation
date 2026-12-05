# Baseline

База: **48856211a535a7a46e340b032a9aaf0d085a48bb**. Чистий detached worktree, той самий legacy Linux amd64 camera image, що й для кандидата: `sha256:1653eb3241db282628fab9a528328aede57d556c0f16bdaa3e0d7ef3c49faed9`. CPython 3.12.3, NumPy 1.26.4, OpenCV 4.6.0, ROS 2 Jazzy. Docker network none, без GPU/пристроїв/сокета Docker.

| Група | Run | PASS | FAIL | ERROR | SKIP | Exit |
|---|---:|---:|---:|---:|---:|---:|
| Сім наявних архівних модулів + witness, ROS bootstrap, cleanup | 146 | 146 | 0 | 0 | 0 | 0 |
| Вісім суміжних офлайн-модулів | 80 | 79 | 0 | 0 | 1 | 0 |
| Разом | 226 | 225 | 0 | 0 | 1 | |

`test_runtime_gc.py` у baseline відсутній, тому baseline результат для нього NOT APPLICABLE. Skip — реальний MAVLink 2 serialization round trip, пакет `pymavlink` відсутній в образі. [Основний stdout/stderr](baseline.log) · [Додатковий](baseline-extra.log). Команди й оточення у `run-targeted.sh`, `run-extra.sh`. Початкові відмови доступу до власного temp bind mount збережено окремо. Вони передували виконанню тестів і не включені до цієї таблиці.
