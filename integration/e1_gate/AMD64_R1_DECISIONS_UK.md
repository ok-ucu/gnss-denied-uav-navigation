# AMD64-R1 · підтримувана конфігурація, штатна процедура, критерії Е1–Е5 і умови допуску

> **Рішення команди 2026-12-08:** файл погодження для запуску більше не потрібен. `--execute` запускає етап без `--approval`. Якщо файл передано, його прив'язка перевіряється як раніше. Технічні захисти gate (маніфест, чисте дерево, кандидат, ізоляція, ідентичність, DISARMED, нуль vision, cleanup) не змінено. Розділи нижче, що описують погодження, стосуються лише необов'язкового файлу.

Статус документа: інженерне рішення для підпису. Воно закриває відкриті пункти 1–5 з `AUTHOR_ACTION_REQUIRED.md` пакета `handoff/legacy-phase1-author-final-20261206`. Набирає чинності після підписів, описаних у розділі 6. До того діють `runtime_admitted=false`, `execution_allowed=false`, `forwarding_enabled=false`.

Не повторюються: офлайн EKF3 (217 PASS, 43 BIN), V9 62/62, TIMESYNC 7/7, Е0, прийняті інспектор і синтетичний runner.

## 1. Чому Codex блокувався на Е1

Блокування було коректним: на ревізії `53af62d2` не існувало жодного шляху, яким Е1 можна було б виконати й не порушити його ж критерії. Причин шість, і кожна сама по собі достатня.

1. **У коді немає виконуваного no-vision шляху для amd64.** `launch_phase1.py:137–138` відхиляє `--execute` для native candidate без `--simulation-disarmed-vision`. Цей прапор вмикає vision ingress до SITL, а Е1 вимагає нуль vision. Отже штатний launcher або відмовляє, або порушує межу Е1.
2. **Branch guard не пускає перевірений код.** `launch_phase1.py:40–42` дозволяє лише `gazebo-sitl-integration` (`1fb0afd`, 16.11) та `phase1-integration-merge` (`348cdd8`, 18.11). Жодна з цих гілок не містить `53af62d2`, інспектора чи runner.
3. **Прийняті інструменти за конструкцією не застосовні до цілі.** Інспектор підтримує лише цілі в `network none` з read-only bind mounts. Цільовий стек має internal network і RW-mount `/run/integration`. Runner керує лише власними синтетичними контейнерами. Їхній ACCEPTED не міг закрити Е1 цільового профілю.
4. **Для «нуля vision» не було точки спостереження з повним покриттям.** SITL слухає не лише TCP 5760, а й 5762/5763. Transport сам надсилає `PARAM_REQUEST_*` і `SYSTEM_TIME`. Мережевий запис на одному порту не доводить відсутність vision за все вікно, тому Codex правильно ставив NOT TESTED.
5. **Е1 був перевантажений суперечливими вимогами.** Е1 вимагав доказ завантаженого MAVROS overlay, який живе лише в transport, і водночас нуль vision без transport. Поля «рецензент», «погодження», «approved commit» були `null`. Агент не може заповнити їх сам, а процедури їх заповнення не було.
6. **Наступний блокер уже закладено для Е3/Е4.** `physics_clock_mapping.py:23` і `phase1_transport.py:66–67` приймають лише arm64 `PATCHED_SHA 047e4f…` або vision permit. Для amd64 firmware `d8c8aa…` clock-only і capture-only маршрути закриті в коді.

## 2. Рішення щодо підтримуваної конфігурації AMD64-R1

Машинний варіант: [`AMD64_R1_MANIFEST.json`](AMD64_R1_MANIFEST.json). Gate перевіряє його SHA-256 перед будь-якою дією.

| Компонент | Рішення | Обґрунтування |
|---|---|---|
| Хост | Linux amd64, NVIDIA GPU, Docker Engine + Compose v2, NVIDIA Container Toolkit, `/usr/share/glvnd/egl_vendor.d/10_nvidia.json` | Єдиний профіль, на якому виконано V9 |
| Physics | `sha256:1653eb32…9faed9` | Образ V9 62/62 |
| FCU | `images.fcu` маніфесту | Образ із `SITL.Dockerfile` з патчами журналу (`SITL_LOG_DRAIN_ON_EXIT.patch`, `SITL_STARTUP_FMT_NO_DROP.patch`, рішення 2026-12-09), збирається `rebuild_fcu_image.sh`. `9fd0c162` (V9 runtime-доказ, без патчів журналу) після перебудови переходить у `retired_images`, де вже є `8195bb92` |
| Firmware (живий процес) | `/run/integration/artifacts/arducopter`, SHA-256 = `firmware.sha256` маніфесту, ArduPilot `9279df61…` | Так запускає `phase1.compose.yaml`; Е1 звіряє `/proc/1/exe`. Попередня прошивка `d8c8aa11…0d36` обрізала хвіст журналу на SIGTERM і мала стартову втрату `SIM2` |
| Transport | `sha256:eeba4181…5aaf` | Єдиний amd64 transport із доказом (TIMESYNC 7/7). «Історичний pinned» `acd5f652…` належить arm64-профілю й до amd64 не стосується |
| Overlay | `libgnss_mavros_time_patch.so`, SHA-256 `0439624d…7f83` | Атестується в Е3, першому етапі, де стартує MAVROS |
| Параметри, усі етапи Е1–Е5 | `copter.parm → gazebo-iris.parm → externalnav.parm` (`92b32a48…`, `56faf306…`, `750208a4…`) | `externalnav.parm` має `VISO_TYPE 1`, тому FCU логує кожне vision-повідомлення як VISP/VISV/VISO. Це робить DataFlash чутливим свідком нуля vision. Один набір для всіх етапів означає, що ідентичність Е1 переходить на Е3–Е5 без повторної атестації. `camera.parm` лишається лише історичним профілем V9 |
| Світ | `iris_runway` з перевіреного `patched_c_world.sdf`, сонце `cast_shadows=false` через `install_runtime_world` | Закриває проблему тіней і текстури, через яку були EMERGENCY_LAND |
| VIO | pin `d33f6600…`, чотири файли за хешами `prepare_vio.FILES` | Без змін |
| Ревізія | `phase1-integration-merge` fast-forward на коміт із `integration/e1_gate` (`348cdd8` є предком `53af62d2`) | Branch guard не змінюється. Погодження прив'язує точний HEAD |
| Пороги | source age **157 мс**, transport freshness **200 мс**, mapping uncertainty **20 мс**, continuity **500 мс**. 180 мс лише історичний критерій | Без змін контракту |

Між `4d12cbb` (V9) та `53af62d2` змінено лише `integration/linux_gpu/check_timesync.sh`. Ця зміна додає тільки новий каталог `integration/e1_gate/`. Шлях VIO source-only побайтово той самий, що у V9.

## 3. Штатна процедура Е1

Точка входу: [`run_e1_gate.py`](run_e1_gate.py). Gate запускає лише сервіси `physics` і `fcu` з `phase1.compose.yaml` + `linux_gpu/phase1.gpu.nvidia.yaml`. Це ті самі визначення, що їх використають Е3–Е5. Transport, MAVROS і VIO не стартують, тож у стеку немає процесу, здатного надіслати vision.

Головний свідок — власний DataFlash-лог FCU (`LOG_DISARMED 1`). Він покриває всі serial-порти від завантаження до зупинки. Він також містить `PARM` з фактично застосованими значеннями, тому окремий `PARAM_REQUEST` не потрібен.

```bash
# 0. Один раз: чисте дерево на погодженому коміті
git switch phase1-integration-merge && git status --porcelain   # має бути порожньо
MANIFEST_SHA=$(sha256sum integration/e1_gate/AMD64_R1_MANIFEST.json | cut -d' ' -f1)

# 1. Офлайн-тести gate (без Docker)
python3 -B -m unittest discover -s integration/e1_gate -p 'test_*.py'

# 2. Підготовка без запуску: перевіряє маніфест, кандидата, хеші, генерує run-каталог
python3 -B integration/e1_gate/run_e1_gate.py --run-id 20261207-e1prep \
  --manifest-sha256 "$MANIFEST_SHA" \
  --runtime-candidate integration/linux_gpu_runs/<candidate>.json      # exit 2 = PREPARED ONLY

# 3. Погодження: заповнити E1_APPROVAL.template.json (зберігати поза Git)

# 4. Виконання
python3 -B integration/e1_gate/run_e1_gate.py --run-id 20261207-e1a \
  --manifest-sha256 "$MANIFEST_SHA" \
  --runtime-candidate integration/linux_gpu_runs/<candidate>.json \
  --approval ~/approvals/E1-AMD64-R1.json --execute
# exit 0 = E1 PASS, 1 = FAIL, 2 = BLOCKED / NOT TESTED
```

Що робить виконання, по кроках:

1. Звіряє маніфест із SHA-256, перевіряє чисте дерево, HEAD і погодження (scope, коміт, маніфест, строк дії, `approved_by`, необов'язкове `reviewed_by` — див. §7, бюджет запусків). Перевіряє кандидата через `runtime_candidate.load_candidate` і його збіг із маніфестом.
2. Перевіряє, що імена контейнерів і мережі вільні, образи мають `linux/amd64`, а `state/fcu` порожній.
3. Виконує `docker compose up -d --no-build --pull never physics fcu`.
4. Перевіряє ізоляцію за `docker inspect`. Перевіряє internal-мережу без сторонніх endpoints, FCU у netns physics, відсутність опублікованих портів, privileged, cap_add і devices. GPU дозволено лише для physics. Перевіряє точний набір mounts з RO/RW і restart `no`.
5. Читає живу ідентичність FCU з його namespace: `sha256sum /proc/1/exe`, `readlink`, `/proc/1/cmdline` (порядок `--defaults`), `/proc/1/maps`, `/proc/1/stat` і SHA-256 трьох файлів параметрів.
6. Тримає вікно `hold_s=120` с. Witness DISARMED heartbeat (`verified_disarmed.py`, лише читання, 30-секундні вікна) працює безперервно. Після кожного вікна знімається `/proc/net/tcp*` FCU: на 5762/5763 не має бути з'єднань, на 5760 — щонайбільше одне (witness).
7. Повторно читає ідентичність: PID 1 той самий (starttime), ELF той самий.
8. Зупиняє лише власні контейнери за повним ID через перевірений `run_source_runtime.stop_owned` і фіксує фінальний стан і exit codes. Volumes і мережа не видаляються, їх лише записують у звіт.
9. Аналізує `state/fcu`: інвентар з SHA-256 і рівно один `logs/*.BIN`. DataFlash розбирає власний парсер без залежностей, формат звірено з `pymavlink.DFReader`.
10. Пише `E1_RESULT.json` з вердиктом кожного критерію.

## 4. Критерії Е1–Е5

### Е1 · ідентичність, ізоляція, DISARMED, нуль vision (цей gate)

| ID | PASS, якщо | Інакше |
|---|---|---|
| E1.1 admission | маніфест і погодження збіглися з HEAD, дерево чисте, кандидат збігся з маніфестом | BLOCKED до старту |
| E1.2 isolation | усі перевірки кроку 4 без порушень | FAIL |
| E1.3 live identity | `/proc/1/exe` = `firmware.sha256` маніфесту, шлях `/run/integration/artifacts/arducopter`, порядок `--defaults` і три SHA-256 = маніфест, PID 1 не перезапускався | FAIL |
| E1.4 parameters applied | кожен ключ `externalnav.parm` є в `PARM` з тим самим значенням (float32). Відсутні ключі з image-defaults лише звітуються | FAIL. NOT TESTED, якщо лог неповний |
| E1.5 persistence fresh | `state/fcu` порожній до старту, після зупинки зафіксовано інвентар з SHA-256 | BLOCKED |
| E1.6 DISARMED | кожне 30-секундне вікно witness PASS, у DataFlash немає `EV Id=10` та `ARM ArmState=1` | FAIL |
| E1.7 zero vision ingress | `VISO_TYPE≠0` у `PARM`, 0 рядків `VIS*`, немає сторонніх TCP на 5760/5762/5763 | FAIL. NOT TESTED, якщо лог неповний |
| E1.8 cleanup | обидва контейнери зупинено за ID, `Running/Paused/Restarting=false`, `Pid=0` | FAIL або NOT TESTED |

Цілісність логу (передумова E1.4/E1.7): розбір без пропущених байтів і без обрізаного останнього запису, `DSF.Dp=0`, `PARM` присутні. Покриття проміжку перевірок доводить атестація зупинки SITL `evidence/SITL_STOP.json` (`sitl_stop.py`): `GRACEFUL`, `coverage=PASS`, а останній запис і останній `DSF` у BIN не раніше цільового часу FCU (`log_covers_checks`). Без атестації — NOT TESTED. Тривалість логу за часом FCU має бути **≥48 с**. Це 0,4 × 120 с, бо V9 показав real-time factor ≈0,53 (10 Гц sim проти 5,32 Гц wall). SERIAL0 у SITL шле лише HEARTBEAT без `time_boot_ms`, це підтверджено на опублікованих `tcp.bin`. Тому крос-перевірка за witness лишається додатковою і NOT TESTED не блокує.

**Е1 PASS = усі вісім PASS.** Достатньо одного PASS-запуску. Бюджет погодження — до 3 спроб.

### Е2 · VIO source-only

Пряме успадкування V9 відхилено. Чинна процедура і критерії: [AMD64_R1_E2_DECISION_UK.md](AMD64_R1_E2_DECISION_UK.md). Це V9-харнес з `externalnav.parm`, серія 3×60 с + 1×300 с, критерії E2.1–E2.6.

### Е3 · clock-only

Чинна процедура і критерії: [AMD64_R1_E3_DECISION_UK.md](AMD64_R1_E3_DECISION_UK.md). Маршрут `ClockOnlyRoute`, точка входу `run_e3_r1.py`, критерії E3.1–E3.11, серія 3×60 с + 1×240 с.

### Е4 · capture-only (та сама сесія, що Е3, якщо достатньо доказів)

- Обидва канали: ROS-odometry VIO і MAVROS wire, повні, з монотонними мітками.
- source age ≤157 мс, transport freshness ≤200 мс, gaps ≤500 мс (V9: max 268 мс), reset обробляється без «старих» повідомлень.
- Дедлайни permission виконано, original permission не розширено.
- Нуль vision egress: 0 у журналі interlock і 0 `VIS*` у DataFlash.
- 3 прогони + 1 довгий ≥200 с.

### Е5 · DISARMED vision ingress / fusion (окремий допуск після Е4)

Маршрут: `launch_phase1.py --simulation-disarmed-vision` на тому ж AMD64-R1.

- Позитивний контроль свідка: VISP/VISV > 0. Це заразом підтверджує чутливість E1.7 на цій прошивці.
- EKF3 використовує ExternalNav: `MSG` «using external nav data» і XKFS/джерело `EK3_SRC1_*=6` активне.
- Innovations: тест-ратіо XKF3/XKF4 для vision < 1,0 у ≥99 % вибірок, без EKF failsafe.
- Dropout 2 с: EKF фіксує втрату, після відновлення fusion повертається за ≤5 с. Reset counter обробляється.
- Нерухомий DISARMED: горизонтальна похибка відносно GT Gazebo, синхронізованої через applied mapping, RMS ≤0,3 м, max ≤0,5 м за 120 с.
- ARM, mode, політ — поза Е5.

Числові пороги Е5 — моя пропозиція для старту. Власник допуску може їх змінити до погодження Е5.

## 5. Код для Е3/Е4

`ClockOnlyRoute` реалізовано в `integration/clock_only_route.py` разом із clock-only режимом `phase1_transport.py`. Деталі: [AMD64_R1_E3_DECISION_UK.md](AMD64_R1_E3_DECISION_UK.md). Для Е4 (capture-only) потрібен окремий маршрут з VIO і тим самим interlock.

## 6. Умови допуску та ролі

| Роль | Хто | Що підписує |
|---|---|---|
| Власник допуску (`approved_by`) | Олена Кулиняк, Group Manager | необов'язковий файл погодження, якщо команда його використовує |
| Незалежний рецензент (необов'язково) | лише якщо команда явно попросить ревю. Не автор gate і не оператор запуску | те, що команда попросить переглянути |
| Оператор | Соломія Лещук, Linux operator | запуск за розділом 3, публікація `E1_RESULT.json` і evidence |

Правила:

1. **Погодження прив'язується до точних артефактів**: `scope`, `profile`, `commit` (HEAD), `manifest_sha256`, `valid_until`, `max_runs`, `reference`. Gate відмовляє за будь-якої розбіжності. Поле `reviewed_by` необов'язкове (§7). Файл погодження приватний і в Git не потрапляє.
2. **FAIL зупиняє етап.** Новий запуск — лише після аналізу причини, а для зміни коду — з новим погодженням. NOT TESTED (неповний доказ) можна повторити в межах `max_runs`.
3. **Переходи:** Е1 PASS і Е2 PASS (серія R1, можна паралельно) → PR ClockOnlyRoute → Е3 PASS і Е4 PASS → окреме погодження Е5. Е5 не допускається без Е4 PASS.
4. **Будь-яка зміна** образу, firmware, параметрів, світу, VIO pin чи коду `integration/` поза `e1_gate` означає новий маніфест або новий коміт. Тоді потрібен новий Е1. Тоді також потрібна нова серія Е2. Це повторний збір runtime-доказів, а не нове незалежне ревю.
5. Прапорці `runtime_admitted`, `execution_allowed`, `forwarding_enabled` у коді не змінюються. Окремий файл погодження для запуску не потрібен.

## 7. Політика ревю та розмежування понять

Рішення команди: незалежне людське ревю **необов'язкове**. Його не вимагають для розробки, експериментальних симуляцій чи звичайної інженерної роботи. Його проводять лише тоді, коли команда явно про це попросить. Новий коміт, зміна документації чи адміністративна зміна самі по собі не запускають нового циклу ревю. Звіт про ревю не є обов'язковим результатом розробки. Замінної обов'язкової ролі (аудитора, комісії, зовнішнього валідатора) немає.

| Поняття | Що це | Чи потрібне незалежне ревю |
|---|---|---|
| Розробка | Зміни коду, тести, документація | Ні |
| Експериментальна симуляція | Запуск у SITL/Gazebo для пошуку дефектів. Код не мусить бути доведено правильним до запуску. FAIL — легітимний інженерний результат | Ні |
| Збір runtime-доказів | `E*_RESULT.json`, BIN, журнали, ідентичності, збережені без змін | Ні |
| Технічна валідація | Автоматичні критерії gate (E1.x, E2.x, E3.x) на цих доказах | Ні |
| Формальне приймання | Окреме рішення команди про етап. Не є передумовою експерименту | Ні, якщо команда не попросить |
| Незалежне ревю | Необов'язкова практика на запит команди | — |
| Дозвіл на виконання | Окремий файл не потрібен. Запуск — `--execute`. Необов'язковий файл погодження, якщо передано, перевіряється | Ні |
| Безпека фізичного обладнання | Лише симуляція: internal network, без devices і опублікованих портів, DISARMED, без ARM/mode/PARAM_SET | Ні. Захисти зберігаються |

Незмінними лишаються ізоляція симуляції, захист від підключення до фізичного обладнання, перевірка дозволу на виконання, перевірка цілісності джерела й артефактів, runtime-моніторинг, watchdog і failsafe, аварійна зупинка, cleanup власних процесів, цілісність доказів і технічні критерії приймання.

**Контракт дозволу в коді.** `run_e1_gate.py`, `run_e2_r1.py` і `run_e3_r1.py` запускаються з `--execute` без файлу погодження. Якщо `--approval` передано, `check_approval` перевіряє `scope`, `profile`, `commit` = HEAD, `manifest_sha256`, `approved_by`, `reference`, `valid_until` і бюджет `max_runs`. Поле `reviewed_by` необов'язкове. Рішення команди від 2026-12-08.

Історичні документи в `evidence/` і `handoff/` описують попередню політику і лишаються без змін як історія. Чинних вимог вони не встановлюють.
