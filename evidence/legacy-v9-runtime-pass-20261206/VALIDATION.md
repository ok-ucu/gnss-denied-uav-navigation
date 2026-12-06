# Архів 20261206 · незалежна перевірка v9

**Phase 1 HOLD.** Інтегрований повторний запуск BLOCKED. Для точного кандидата й локальних образів немає окремого чинного runtime-погодження. Поточні worktree містять незакомічені overlays. Запуск затвердженим launcher потребує допущеної чистої ревізії. Погодження історичних SHA цього дерева не охоплюють. Gazebo, SITL, GUI й hardware у цій перевірці не запускались.

## Ідентичність

Оригінал `/home/solomiia/Downloads/changed-files-20261206.zip`, 867591885 байтів, SHA-256 `f36436ab3a9db035d4e3aacd941e6bfa1e257138f8b0c9942077216220c486c4`. CRC PASS, 311/311 зовнішніх і 254/254 внутрішніх SHA-256 PASS. Повний inventory у `archive-inventory.txt`. Прочитано STAND_RUN_UA, TASKS і три авторські документи. Оригінал містить обидва v9 патчі, legacy GC diagnostic overlay, вихідні файли, тести, дослідницькі скрипти, вкладені журнали, системні метадані, DataFlash, heartbeat і pose/сенсорні записи.

`origin/main` після fetch — `abd4a52b6d972b14e88652e87a7dae3cff39d5d3`. Заявлена база архіву — `48856211a535a7a46e340b032a9aaf0d085a48bb`. Обидва worktree detached на цій базі. Застосовано рівно відповідні авторські патчі. Незакомічені дерева ідентифіковано через окремий тимчасовий Git index.
- Без derotation: tree `d879d5918d720abf2c5baf084b24f2770257c72e`, патч SHA-256 `7f99a193d7b825e064a7862042c3c5767bad50b256445b4ad8217f33599dddc3`.
- З derotation: tree `77d5bea7d233fdb9d22738a6ff594a7f5bd0a131`, патч SHA-256 `97e1edabb8d57a0da3779a235deb23ffa89b070f074b0fa98928887cd7faedf2`. Усі 19 окремо наданих файлів коду/тестів тотожні цьому варіанту. Три з них відрізняються у варіанті без derotation.
- Повні Git diffs включають нові файли. Стан основного checkout і refs доступний у `git-identity.log`.

## Фактичні зміни

Outbox перевіряє вік **перед** put і receiver перевіряє його повторно при прийманні. IPC діагностика використовує окремі одноосібно записувані записи й process-local lock. Перший fault має джерело, monotonic, sequence та дані worker exit. Патчі також додають rolling windows, incremental IMU preintegration, bounded clock wait, 3-мс flush, політику GC gen2, змінну тривалість 60–300 с, shutdown/diagnostic зміни та узгоджують критерій віку публікації з 157 мс замість 180 мс. Derotation окремо змінює шлях аудиту QualityGate. Ці зміни потребують окремого runtime review.

ROS Jazzy bootstrap із локальним `set +u` (`run_vio_source_probe.sh:26–28`), shutdown через `rclpy.try_shutdown()` (`observe_frame_bridge.py:76`), direct parameter_bridge (`vio_sensor_capture.py:172`) та physics `init=True` (`linux_gpu/run_source_runtime.py:133`) присутні. Це підтвердження коду, з offline fixtures у журналах.

## Відтворення

Попередній `origin/main`: пакет віком 2 с доставлено, fault відсутній. `first()` пережив 2-секундний timeout після смерті власника shared lock. `old-repro.log` exit 0 означає успішне відтворення дефектів. У v9 коді `isolated_imu.py:140,180,321–336` ці сценарії проходять регресійні тести. Тест v9 із загиблим дочірнім процесом перевіряє відсутність shared locks у fault/stop/counter та обмежені читання і діагностику. Окрема queue-aging проба навантажує і producer, і receiver.

## Походження авторських запусків

SHA-256 обох v9 патчів побайтово збігаються з копіями в evidence/rog та записами tree-cand9*. Авторські v9 run IDs і matrix logs пов'язують прогони з base + patch. `SOURCE_RUNTIME.json`/ `PREPARATION.json` і результати самі по собі не містять Git tree digest розгорнутого коду. Архів свідчить про перевірку автора на Podman/RTX 4090, зі спеціальним rog_run.sh, який явно не відтворює Docker ownership/inspect перевірки штатного launcher. Це не незалежний runtime PASS точного дерева на локальному стенді. При 2 CPU авторські записи містять збої, зокрема v9cpu2recheck1 FAIL publication/subscriber availability 1.275835/1.275188 с без worker fault. Вкладені SOURCE_RESULT.json й журнали залишено без змін в оригінальному ZIP.

GC кореляція на діагностичному legacy-стенді є додатковим доказом механізму. Перший trigger історичного vioprobe4 лишається UNKNOWN. Немає запису першого writer/exception/exit для того запуску.

## Свіжі перевірки

В обох worktree виконано всі надані модулі тестів і суміжні офлайн-регресії у наявному camera image `sha256:1653eb3241db282628fab9a528328aede57d556c0f16bdaa3e0d7ef3c49faed9`, CPython 3.12.3, ROS Jazzy, NumPy 1.26.4, OpenCV 4.6.0. Точна команда в `test-offline.sh`. Container network none та read-only. Тести інтегрованої симуляції і ширший повний discover не виконувалися. Старий micro-repro запущено на хості: `PYTHONPATH="$PWD/old-module" timeout 10 python3 -B old-repro.py` з модулем, експортованим через git show origin/main:integration/isolated_imu.py.

| Варіант | Run | PASS | FAIL | ERROR | SKIP | Exit |
|---|---:|---:|---:|---:|---:|---:|
| Без derotation | 270 | 268 | 1 | 0 | 1 | 1 |
| З derotation | 274 | 272 | 1 | 0 | 1 | 1 |

В обох єдиний FAIL — `test_heartbeat_witness.WitnessAdmissionTests.test_shell_dispatch_precedes_prerequisites_and_preserves_legacy_body`. Поточний скрипт порівнюється з базовим git HEAD, а overlay змінює його тіло. Це спостережений identity FAIL, а поведінку після коміту не перевіряли. SKIP — MAVLink2 wire round trip без pymavlink. Bash syntax та ROS imports PASS.

Обидва micro-repro на v9 exit 0: при t=2 доставлено 0 прострочених пакетів, причина `queue_full_backlog_expired`. Дочірній процес не знаходить shared locks цього latch і після його виходу `first()` повертає `after_holder_death` у межах 2 с. Дві receiver паузи 1.05 і 2.00 с дали 0 прострочених прийнятих пакетів і `receiver_packet_expired`. PASS для цих відтворень у двох варіантах.

Прямий розбір 12 вкладених v9 SOURCE_RESULT: сім запусків по 62 PASS, один 60 PASS / 2 FAIL і чотири ранні результати з трьома FAIL. `author-run-inventory.log` містить файли, конкретні критерії та деталі. Це авторські докази, без нового локального симуляційного прогону.
