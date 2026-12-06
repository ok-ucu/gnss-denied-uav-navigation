# AMD64-R1 Е2 · комплексна офлайн-оцінка

**V9 — HISTORICAL PASS, 62/62. Актуальний AMD64-R1 Е2 — BLOCKED, усі 62 runtime-критерії NOT TESTED.** Конфігурації відрізняються, поведінкова еквівалентність не доведена. Gate Е1 технічно ACCEPTED, цільовий Е1 NOT TESTED. Phase 1 — HOLD.

## Контракт і ревізії

Авторський документ §4 визначає VIO source-only і критерій 62/62. За відсутності підстав для успадкування застосовується задокументований сценарій повторної валідації (три спостереження по 60 с і одне ≥200 с, кожне 62/62), з погодженням застосування для фактичного R1 маршруту. Пізніше автор прямо відхилив автоматичне успадкування через різні параметри. Порядок §6 вимагає цільового Е1 PASS перед Е2. [Авторський контракт](https://github.com/ok-ucu/gnss-denied-uav-navigation/blob/fb952666de119f9c3a81f1ccecea5ac0a1b64ec0/integration/e1_gate/AMD64_R1_DECISIONS_UK.md#L99-L103) · [Остаточні рішення](https://github.com/ok-ucu/gnss-denied-uav-navigation/blob/fe9ce5334937602b51aa06ba7ea740702de4cf3f/evidence/amd64-r1-e1-final-closure/E1_AUTHOR_DECISIONS.md)

Зафіксовано source R1 `fb952666de119f9c3a81f1ccecea5ac0a1b64ec0`, tree `4f19dd66a6083b5ab02660823c993bb904a399b4`; V9 `4d12cbbdee58192d2fb886992c558ee764ca3cc1`, tree `d879d5918d720abf2c5baf084b24f2770257c72e`; V9 evidence `08ed82ed1d2b825c66fc4cd2df8a4b2bef9149f8`, run `20261206-v9disarmed1`. Перевірено також review Е1, originality, legacy-base й intake refs. SHA-256 R1 manifest `1ffdd7097c56c6b78f6a0d136ce44ef008bd8bca22dfd3e0217243c6565b1719`. [Git-ідентичності](git-identities.log)

## Історичний доказ і повна матриця

Відтворено весь структурований SOURCE_RESULT із сирої публікаційної копії V9. Рівність включає **всі 62 перевірки, їхні деталі, межі й вимірювання**. Окремий арифметичний перерахунок звірив кількості, timestamps і максимуми.

| Властивість | Історичний доказ |
|---|---|
| Спостереження та доставка | 60.049223845 с; 310/310; строгий порядок і точний збіг послідовностей timestamps. Незалежний RX — `observer/input.jsonl`, його `output.jsonl` порожній. |
| Максимальні прогалини | Публікатор 268.288751 мс; RX 268.664282 мс, включено хвіст до кінця спостереження. Поріг 500 мс wall. |
| Вік і IPC | Максимум source age 38.000 мс sim при порозі 157 мс sim. Максимум IPC 32.042929 мс, 14607 записів. Для цього максимуму критерій валідатора вимагає наявність trace, окремого порога IPC не додавали. |
| IMU, clock, worker | Максимальний IMU gap 1.000 мс sim при порозі 20 мс. 31388 clock-записів. Worker зупинився без fault і failure. Gaps та recoveries за summary — 0. |
| Життєвий цикл | Launcher і collection exit 0; runtime startup/VIO/cleanup PASS. Обидва контейнери exit 0 за terminal inspect, журнал cleanup збережено. |

[62 фактичні критерії та умови](E2_VALIDATION_MATRIX.csv) містять точні ID, очікувані величини, первинні файли, статус історичної перевірки й актуальний NOT TESTED. Вони охоплюють readiness, profile/overflow, witness, форму камери, publication/receiver, timestamps, native camera/clock/IMU та ресурси в кожній фазі, IPC і повноту raw evidence. Усі 62 повторно обчислено штатним аналізатором. Власний арифметичний розрахунок окремо звірив основні метрики, він не є другою реалізацією всіх 62 критеріїв. Історичний scope — нормальний OFF/ON/OFF. Внутрішній час генерації камери/bridge, fault injection і FCU latency в первинному звіті NOT TESTED. [Вивід перерахунку](historical-reanalysis.log) · [Первинні runtime-матеріали](https://github.com/ok-ucu/gnss-denied-uav-navigation/tree/08ed82ed1d2b825c66fc4cd2df8a4b2bef9149f8/evidence/legacy-v9-runtime-pass-20261206/runtime)

Оригінальний V9 ZIP звірено з локальним sidecar SHA-256 `22e4296c5600c6a9dc6a584628619b916eb467c2a6bcc6cee81e922737b3f5e7`. Для перерахунку використано опубліковані Git blobs того самого run ID. [Перевірка ZIP](archive-sha.log)

## Конфігурації

Збіглися physics і FCU image IDs, статичний ELF та перші два defaults за Е0, VIO pin і чотири запаковані файли, релевантне VIO/source-only дерево за авторськими exclusions та хеш офлайн-згенерованого світу з історичним світом. Локально read-only підтверджено три image IDs, x86_64, Quadro T2000 Max-Q, Docker та Compose. Це статичні докази. [Порівняння](E2_CONFIGURATION_COMPARISON.json) · [Сирий вивід хоста](host-images.log)

**Розбіжності.** Історичний source-only launcher використовує `linux_gpu/camera.compose.yaml`, який завантажує `camera.parm` і запускає firmware із `/opt/phase1/arducopter`. Маніфест R1 вимагає `externalnav.parm`; авторська E1 procedure використовує `phase1.compose.yaml` та NVIDIA overlay і firmware із `/run/integration/artifacts/arducopter`. Сам історичний launcher на незміненому R1 source усе ще має жорстко заданий camera profile. Запуск цього маршруту сам по собі не перевірить R1 параметри. Це розбіжність застосовності процедури, а не спостережений runtime-збій алгоритму. [Історичний Compose](https://github.com/ok-ucu/gnss-denied-uav-navigation/blob/fb952666de119f9c3a81f1ccecea5ac0a1b64ec0/integration/linux_gpu/camera.compose.yaml#L33) · [Маніфест](https://github.com/ok-ucu/gnss-denied-uav-navigation/blob/fb952666de119f9c3a81f1ccecea5ac0a1b64ec0/integration/e1_gate/AMD64_R1_MANIFEST.json)

Профіль R1 додає 16 ключів і вилучає один overlay-ключ. Два спільні значення однакові. V9 BIN підтверджує всі три ключі історичного overlay та дає фактичні VISO/GPS/EKF значення, що відрізняються від запропонованих R1. Обрізаний хвіст BIN зафіксовано. Фактично завантажені R1 параметри, ефективний NVIDIA/Compose профіль та середовище процесів відсутні. Потенційний вплив різниць на source-only часові й ресурсні метрики UNPROVEN. [Повний diff і PARM](E2_PARAMETER_PROFILE_DIFF.md)

## Офлайн-дефект і перевірки

Підтверджено два відтворення однієї помилки звітування: однакові wall timestamps публікацій і нульовий host span нативного сенсора спричиняли ZeroDivisionError до повернення verdict. Додано захист у розрахунку діагностичного rate та дві регресії. Невалідна публікація зберігає FAIL порядку, некоректний native span формує FAIL parseable evidence. Коректний історичний звіт після патча структурно ідентичний оригіналу. Пороги, navigation і admission не змінено. [Повторне відтворення publication](duplicate-clock-before.log) · [Повторне відтворення native](native-clock-before.log)

SourceProbeTests — 20 PASS, 0 FAIL, 0 ERROR, 0 SKIP. Покрито відсутній/дубльований RX, порядок і невалідні timestamps, порожню або неповну статистику, readiness, stale clock, worker faults та звіт при відмовах. Історичні інтеграційні набори не повторювалися. [Команди, ревізія та exit codes](E2_TEST_RESULTS.json) · [Сирий unittest](offline-tests.log)

## Остаточний статус

Пряме успадкування Е2 відхилено автором. Офлайн-результати закривають перевірку старого доказу, статичне порівняння та локальну помилку звітування. Для AMD64-R1 не підтверджені всі залежні від майбутнього прогону критерії матриці, включно з реально застосованим профілем, сенсорними часовими мітками, source/receiver availability, IPC/worker і штатним завершенням. [Залишкові вимоги](E2_REMAINING_REQUIREMENTS.md)
