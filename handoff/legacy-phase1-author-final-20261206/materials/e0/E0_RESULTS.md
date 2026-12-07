# Е0 · статична ідентичність amd64

**PASS за статичними критеріями Е0.** Два різні immutable FCU image IDs містять побайтово однаковий /opt/phase1/arducopter і повністю однакові SHA-256 manifests 62 *.parm у default_params. Обидва є linux/amd64. SHA бінарника збігається з вбудованим firmware.sha256 і локальним amd64 export. Обидва ELF x86-64, BuildID a13c234863db9bf2386357fd20dbc499170d040a. Image IDs різні, перевірені файли не встановлюють еквівалентність усіх інших шарів. Docker cp з контейнерів у стані created/PID 0 зафіксовано в *-extract.log. Перша спроба прочитати defaults із файлової оболонки отримала Permission denied для каталогу, тому використано Docker cp без запуску цих контейнерів.

| Компонент | Ідентичність |
|---|---|
| Source review | 53af62d2ab18964b43306c181766287ddccef1ec / a85f34b895d3fd2968d2bae0a87ffa97f2bfc53c |
| VIO | d33f66008fd7b6de332c96dd324b8ddbd320c194, чотири Git blobs збігаються з pin hashes |
| Physics | sha256:1653eb3241db282628fab9a528328aede57d556c0f16bdaa3e0d7ef3c49faed9 |
| FCU V9 source-only | sha256:9fd0c162fa51496d6456fb52001307e56030bf5ed325755a2797e5661435784a |
| FCU для проєкту | sha256:8195bb92e1c8b997f046799ed862d154adb56e5733b2a2cdf859fe968dd987d0 |
| Firmware обох | ArduPilot 9279df6191a772c098b2e4797c95ac954f258d88 / SHA-256 d8c8aa1126156c7c124fddb0dc0908704e0b9779a5b9fc5e40d24fa39b5f0d36 |
| Transport, варіант (а) | sha256:eeba41819880d63018915092d383c5fc6d0a327ec7d230ebe349669975685aaf |
| Overlay | SHA-256 0439624d0179d51e9f1996e9defafffd8790881d31057caf4ce2787450b77f83; source SHA-256 bd3c3d9bcc8328d0db4bb120034a38b54d6a3e3dd584d6894898ac83d26fa402 |
| copter.parm обох | 92b32a48eaebe96ad73e87e21dc4e50b34e901088fbce9131898d1da775bea37 |
| gazebo-iris.parm обох | 56faf306b4e6af69f15082b1a7f9238c30b4ef9fba58612ce34e43b8a63fc584 |
| Шаблон ekf3_dry_run.parm | 851555c655e3b4a84ad2c26309667fccaa01e993e487b40e648e33e5ea4ac58a |
| Проєкт externalnav.parm | 750208a4362dcf9776e7c91a4b4888abbe3187586311b24d8f9c42e3ba305bac |
| Фактичний camera.parm з V9 | ea7b8412b15669e3aecc8a8609165d6a8d0e7b5d6d82aef11d12dce769efd5a5 |

Параметри маршруту задає впорядкований набір copter.parm → gazebo-iris.parm → згенерований externalnav.parm. Останній хеш отримано офлайн за точною операцією генерації з launch_phase1.py:184–185. Це preview, який не використовували для запуску. Historical camera.parm порівняно з цим preview у route-parameters.diff. Різниця маршруту є навіть при однакових firmware і image-defaults.

## Звірка документа Claude

- Е0 просить записати різницю в firmware/defaults між образами. Фактично її немає для arducopter та 62 *.parm. Різні image IDs і різні фінальні overlays параметрів достатні, щоб зберегти вимогу Е2 на конкретній конфігурації.
- Умова вибору transport (а) виконана в частині прив'язки доказів. Опубліковані launcher.log і container-final.txt на b410cdb8d62a9b330577ff3a407eb1cb9e316693 містять точний eeba418…; фінальний стан exit 0, network none. suite.json фіксує 7/7, очікувану негативну пробу, overlay digest і forwarding_enabled=false. Фактичний integration overlay mount ще має бути перевірено в Е1.
- Е3 посилається на --simulation-disarmed-vision. Цей прапор дозволяє bounded DISARMED vision ingress до SITL, тому його не можна трактувати як clock-only маршрут або як доказ нульового FCU vision egress. Документ має розвести ці scopes до запуску. Під час контролю нуля vision у TCP 5760 не слід прирівнювати весь дозволений трафік до TIMESYNC: probe також дозволяє власні read-only parameter queries і SYSTEM_TIME requests (phase1_transport.py:3–4, 380, 418–419).
- Значення 157/200/20/500 мс відносяться до різних величин. Історичні 180 мс потрібно позначати історичним критерієм відповідного source, не переписувати ним записи старих запусків.
- У проєкті маніфесту заповнено статичні поля. Approved integration commit і runtime overlay mount attestation явно null: ідентичність нинішнього review SHA не підтверджує майбутній integration checkout. AMD64_MANIFEST_DRAFT.json не є launcher input. Phase 1 HOLD, всі прапорці допуску false.

Джерело: /home/solomiia/Downloads/Telegram Desktop/РІШЕННЯ_ІНТЕГРАЦІЯ_AMD64.md. Код 53af62d2…: integration/phase1.compose.yaml:38, integration/launch_phase1.py:184–185, integration/phase1_transport.py:3–4, 380, 418–419. Опублікований TIMESYNC evidence: b410cdb8d62a9b330577ff3a407eb1cb9e316693. Контейнери для копіювання видалено. Образи і теги не змінювали, інтегрований runtime не запускали.
