# AMD64-R1 · рішення щодо Е2

> **Рішення команди 2026-12-08:** файл погодження для запуску більше не потрібен. `--execute` запускає етап без `--approval`. Якщо файл передано, його прив'язка перевіряється як раніше. Технічні захисти gate (маніфест, чисте дерево, кандидат, ізоляція, ідентичність, DISARMED, нуль vision, cleanup) не змінено. Розділи нижче, що описують погодження, стосуються лише необов'язкового файлу.

Статус: інженерне рішення для підпису. Замінює правило успадкування Е2 з `AMD64_R1_DECISIONS_UK.md` §4. Пряме успадкування V9 відхилено (`E1_AUTHOR_DECISIONS.md`, рішення B). Тому замість доведення еквівалентності Е2 виконується повторно на R1, і від V9 його відрізняє одна змінна.

## Що блокувало

Для R1 не було source-only маршруту з `externalnav.parm`. `run_source_runtime.py` (V9) завжди завантажує `camera.parm` через `linux_gpu/camera.compose.yaml`. Повторний аналіз старих журналів цього не змінює.

## Рішення

1. **Підтримувана ревізія Е2:** коміт із `integration/e1_gate/run_e2_r1.py` поверх прийнятого джерела E1 `fb952666`. Погодження прив'язується до точного HEAD.
2. **Штатна процедура Е2:** `run_e2_r1.py`. Він бере прийнятий V9-харнес без змін: `run_source_runtime.prepare/execute`, OFF/ON/OFF probe, 62 перевірки, незалежний локальний ROS-приймач і cleanup за ID. Змінюється одне: третій файл `--defaults` у FCU, `camera.parm → externalnav.parm` (SHA-256 `750208a4…`), через compose override. Gate перевіряє, що в `docker compose config` є `externalnav.parm` і немає `camera.parm`.
3. **Образи:** physics і FCU — лише immutable IDs з маніфесту (`images.physics`, `images.fcu`). FCU перебудовується з патчами журналу DataFlash скриптом `rebuild_fcu_image.sh`, який оновлює маніфест.
4. **Докази параметрів беруться з самого FCU.** Після зупинки з власного FCU-контейнера (за повним ID) копіюються `copter.parm`, `gazebo-iris.parm` і `firmware.sha256`. Потім DataFlash `PARM` звіряється з R1. Так закривається відсутність «актуальних R1 PARM-доказів».

## Критерії одного прогону (`E2_RESULT.json`)

| ID | PASS, якщо |
|---|---|
| E2.1 admission | маніфест за SHA-256, чисте дерево, образи = маніфест; необов'язкове погодження `scope=E2`, якщо передано |
| E2.2 runtime | `SOURCE_RUNTIME_RESULT.json`: startup, vio_source, cleanup = PASS |
| E2.3 source 62 | `SOURCE_RESULT.json`: рівно 62 перевірки, усі PASS. Пороги без змін: publication age 157 мс, observer/clock age 200 мс, host receipt і availability 500 мс, IMU gap 20 мс |
| E2.4 R1 parameters | усі ключі `externalnav.parm` у DataFlash `PARM` збігаються, `VISO_TYPE≠0`, три вхідні файли = SHA-256 маніфесту |
| E2.5 zero vision | 0 рядків `VIS*`, немає ARM-подій |
| E2.6 FCU command | порядок `--defaults` у фактичній команді контейнера = маніфест. `firmware.sha256` в образі = `firmware.sha256` маніфесту |

Неповний доказ дає NOT TESTED, а не PASS. Exit codes: 0 PASS, 1 FAIL, 2 BLOCKED/NOT TESTED.

## Приймання Е2

**Е2 PASS = 3 прогони по 60 с і 1 прогін 300 с, кожен з E2.1–E2.6 = PASS.** Усі прогони йдуть на одному коміті й маніфесті. Будь-який FAIL зупиняє серію до аналізу.

`run_e1_e2_series.sh` зупиняється на першому ненульовому коді виходу, тобто і на FAIL, і на NOT TESTED чи BLOCKED. Сам скрипт прогони не повторює. NOT TESTED повторюють вручну з новим `--suffix` (нові ID прогонів) на тому самому коміті й маніфесті. Ліміт `max_runs` (6) діє лише тоді, коли передано необов'язковий запис погодження (`--approval-e2`).

```bash
# Штатно: bash integration/e1_gate/run_e1_e2_series.sh --only e2 ... (бере образи з маніфесту).
MANIFEST=integration/e1_gate/AMD64_R1_MANIFEST.json
MANIFEST_SHA=$(sha256sum "$MANIFEST" | cut -d' ' -f1)
image() { python3 -c 'import json,sys; print(json.load(open(sys.argv[1]))["images"][sys.argv[2]])' "$MANIFEST" "$1"; }
for id in e2a e2b e2c; do
  python3 -B integration/e1_gate/run_e2_r1.py --run-id 2026MMDD-$id --manifest-sha256 "$MANIFEST_SHA" \
    --camera-image "$(image physics)" --fcu-image "$(image fcu)" --execute || break
done
python3 -B integration/e1_gate/run_e2_r1.py --run-id 2026MMDD-e2long --probe-duration-s 300 ...  # ті самі аргументи
```

## Що можна використовувати з попереднього

- V9 `20261206-v9disarmed1` і повторний аналіз 62/62 лишаються історичним еталоном для порівняння розподілів (gaps p50/p95/max, rate). Для приймання R1 вони не використовуються.
- Прийняті компоненти E1 (`dataflash.py`, перевірка погодження, маніфест) використовуються без змін. У `check_approval` додано лише параметр `scope`, за замовчуванням `'E1'`, тож поведінка E1 та сама. 50 E1-тестів проходять без змін.
- Офлайн-валідатор Е2 (`fix/amd64-r1-e2-offline-validator`, 22/22) можна за бажанням застосувати до нових R1-журналів як додаткову перевірку. Приймальний критерій — `E2_RESULT.json`.

## Передумови й порядок

- Цільовий E1 не є технічною передумовою прогонів Е2-R1. Е2 сам атестує FCU (E2.4–E2.6) у власному compose-проєкті. E1 і Е2 можна виконувати паралельно, кожен за своїм погодженням. Обидва PASS потрібні до Е3.
- Через новий коміт погодження E1, видане на `2f4ba81`/`fb952666`, треба переоформити на новий HEAD. Gate прив'язує його до точного коміту. Повторного ревю E1 це не потребує: diff E1-коду — одна сумісна зміна сигнатури. Політика ревю: `AMD64_R1_DECISIONS_UK.md` §7.

## Ресурси й запис буферів (2026-12-12)

На стенді `20261212-e2along` (300 с) дав FAIL E2.2/E2.3: через 9 с після кінця захоплення, коли джерело вивантажувало ~170 МБ буферів, witness зафіксував «Expected DISARMED heartbeat stale >3s». На rog два довгі прогони пройшли, але контейнер physics (Gazebo + джерело VIO) доходив до 1,75–1,77 ГБ при ліміті 2 ГБ (з них ~1,5 ГБ буфери Python), а FCU при 0,2 CPU троттлився в кожному прогоні. Зміни:

| Що | Було | Стало |
|---|---|---|
| `linux_gpu/camera.compose.yaml`, physics | `mem_limit: 2g` | `mem_limit: 4g` |
| `linux_gpu/camera.compose.yaml`, FCU | `cpus: 0.2` | `cpus: 1.0` (як у `phase1.compose.yaml`, E1/E3–E5) |
| `vio_sensor_capture.py` | 120 с IMU/годинника/поз у пам'яті, копія всього вікна на кожен кадр, експорт у кінці | 10 с у пам'яті; кожен запис одразу пишеться у `imu/native_imu/poses/clocks.jsonl` фоновим потоком; файли покривають увесь прогін, експорту в кінці немає |
| Докази | лише `cpu.stat` всередині probe | probe також пише `memory.current/events/pressure`, `io.pressure`; `run_source_runtime` до і після probe знімає cgroup обох контейнерів у `evidence/cgroup-*-<контейнер>.txt` (діагностика, на вердикт не впливає) |

Пороги й 62 перевірки не змінено. Файли `imu.jsonl` і `clocks.jsonl` тепер покривають увесь прогін (раніше лише останні 120 с), тож перевірки неперервності IMU в 300-секундному прогоні охоплюють і його початок. Серію E1/E2 треба пройти заново.

Перевірено на rog (не докази приймання): три довгі прогони E2 (300 с) `20261212-e2ulong`, `e2vlong`, `e2wlong` з цими змінами — PASS E2.1–E2.6. Пік пам'яті physics 2,64–2,66 ГБ (`memory.peak`, разом із кешем записаних файлів) — старий ліміт 2 ГБ перевищив би; `memory.events` max/oom 0. FCU при 1 CPU: `nr_throttled 0`. `imu.jsonl` покриває весь прогін (287 941 рядок за ~288 с).
