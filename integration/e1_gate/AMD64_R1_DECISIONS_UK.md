# AMD64-R1 · підтримувана конфігурація, штатна процедура, критерії Е1–Е5 і умови допуску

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
| FCU | **`sha256:9fd0c162…435784a`** | Той самий ELF і 62 defaults, що й `8195bb92`, але лише `9fd0c162` має виконаний runtime-доказ (V9 startup, DISARMED, cleanup). `8195bb92` виведено з профілю |
| Firmware (живий процес) | `/run/integration/artifacts/arducopter`, SHA-256 `d8c8aa11…0d36`, ArduPilot `9279df61…` | Так запускає `phase1.compose.yaml`; Е1 звіряє `/proc/1/exe` |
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

1. Звіряє маніфест із SHA-256, перевіряє чисте дерево, HEAD і погодження (scope, коміт, маніфест, строк дії, незалежність рецензента, бюджет запусків). Перевіряє кандидата через `runtime_candidate.load_candidate` і його збіг із маніфестом.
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
| E1.3 live identity | `/proc/1/exe` = `d8c8aa…`, шлях `/run/integration/artifacts/arducopter`, порядок `--defaults` і три SHA-256 = маніфест, PID 1 не перезапускався | FAIL |
| E1.4 parameters applied | кожен ключ `externalnav.parm` є в `PARM` з тим самим значенням (float32). Відсутні ключі з image-defaults лише звітуються | FAIL. NOT TESTED, якщо лог неповний |
| E1.5 persistence fresh | `state/fcu` порожній до старту, після зупинки зафіксовано інвентар з SHA-256 | BLOCKED |
| E1.6 DISARMED | кожне 30-секундне вікно witness PASS, у DataFlash немає `EV Id=10` та `ARM ArmState=1` | FAIL |
| E1.7 zero vision ingress | `VISO_TYPE≠0` у `PARM`, 0 рядків `VIS*`, немає сторонніх TCP на 5760/5762/5763 | FAIL. NOT TESTED, якщо лог неповний |
| E1.8 cleanup | обидва контейнери зупинено за ID, `Running/Paused/Restarting=false`, `Pid=0` | FAIL або NOT TESTED |

Цілісність логу (передумова E1.4/E1.7): розбір без пропущених байтів (обрізаний хвіст після `docker stop` допустимий), `DSF.Dp=0`, `PARM` присутні. Тривалість логу за часом FCU має бути **≥48 с**. Це 0,4 × 120 с, бо V9 показав real-time factor ≈0,53 (10 Гц sim проти 5,32 Гц wall). SERIAL0 у SITL шле лише HEARTBEAT без `time_boot_ms`, це підтверджено на опублікованих `tcp.bin`. Тому крос-перевірка за witness лишається додатковою і NOT TESTED не блокує.

**Е1 PASS = усі вісім PASS.** Достатньо одного PASS-запуску. Бюджет погодження — до 3 спроб.

### Е2 · VIO source-only

Успадковується від V9 `20261206-v9disarmed1` (62/62, 310/310) **без повторного запуску**. Умови успадкування: physics `1653eb32`, FCU `9fd0c162`, NVIDIA-профіль, `run_source_runtime.py` і файли VIO-шляху побайтово однакові з `4d12cbb`. На коміті R1 це перевіряє `git diff --quiet 4d12cbb HEAD -- vio integration ':!integration/e1_gate' ':!integration/linux_gpu/check_timesync.sh'`. Якщо diff не порожній, Е2 = 3 прогони по 60 с + 1 довгий ≥200 с, кожен 62/62.

### Е3 · clock-only (після окремого PR, див. розділ 5)

Сесія: physics + FCU + transport у режимі clock-only, vision egress вимкнено в коді.

- Overlay: `/proc/<pid mavros>/maps` містить `libgnss_mavros_time_patch.so`, SHA-256 файла, відображеного з namespace процесу, = `0439624d…`.
- ≥3 applied anchors, ≥10 незалежних FCU brackets, flags `(parsed_no_time_sync, use_time_sync) = (1,0)`.
- freshness ≤200 мс, uncertainty ≤20 мс, без екстраполяції, reset блокує mapping до нових anchors.
- Нуль vision: журнал interlock містить лише TIMESYNC, власні read-only `PARAM_REQUEST_*` і `SYSTEM_TIME`, окремо пораховані. Окремо DataFlash `VIS*`=0 при `VISO_TYPE=1`, як у E1.7.
- Повтор E1.2, E1.3, E1.6 і E1.8 у тій самій сесії.
- 3 прогони + 1 довгий ≥200 с.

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

Числові пороги Е5 — моя пропозиція для старту. Рецензент може їх змінити до підпису Е5.

## 5. Що ще треба змінити в коді (наступний PR після Е1 PASS)

Е3/Е4 на amd64 закриті в коді (причина 6). Потрібен окремий маршрут `ClockOnlyRoute`, аналогічний `SimulationRoute` з `simulation_vision.py`:

- `accepts_firmware(sha)` лише для `firmware.sha256` з маніфесту **і** лише за наявності `E1_RESULT.json` з `e1=PASS` на тому самому коміті й маніфесті;
- у transport vision egress жорстко вимкнено (`VisionEgress` не створюється), `forwarding_enabled=false`;
- у `launch_phase1.py` окремий прапор `--clock-capture-only` разом з `--runtime-candidate`, взаємовиключний із `--simulation-disarmed-vision`. Перевірку рядків 137–138 для решти випадків зберегти.

Це прив'язує допуск годинника до живої атестації Е1, а не до статичного хешу. Тому зміна не ослаблює чинний admission.

## 6. Умови допуску та ролі

| Роль | Хто | Що підписує |
|---|---|---|
| Власник допуску (`approved_by`) | Олена Кулиняк, Group Manager | файл погодження для кожного етапу |
| Незалежний рецензент (`reviewed_by`) | призначає Group Manager. Не автор gate і не оператор запуску | цей документ, маніфест, diff gate, потім `E1_RESULT.json` |
| Оператор | Соломія Лещук, Linux operator | запуск за розділом 3, публікація `E1_RESULT.json` і evidence |

Правила:

1. **Погодження прив'язується до точних артефактів**: `scope`, `profile`, `commit` (HEAD), `manifest_sha256`, `valid_until`, `max_runs`, `reference`. Gate відмовляє за будь-якої розбіжності або якщо `approved_by == reviewed_by`. Файл погодження приватний і в Git не потрапляє.
2. **FAIL зупиняє етап.** Новий запуск — лише після аналізу причини, а для зміни коду — з новим погодженням. NOT TESTED (неповний доказ) можна повторити в межах `max_runs`.
3. **Переходи:** Е1 PASS → Е2 (успадкування) → PR ClockOnlyRoute + ревю → Е3 PASS і Е4 PASS → окреме погодження Е5. Е5 не допускається без Е4 PASS.
4. **Будь-яка зміна** образу, firmware, параметрів, світу, VIO pin чи коду `integration/` поза `e1_gate` означає новий маніфест або новий коміт. Тоді потрібен новий Е1. Е2 переоцінюється за правилом успадкування.
5. Прапорці `runtime_admitted`, `execution_allowed`, `forwarding_enabled` у коді не змінюються. Допуск надає лише файл погодження конкретного етапу.
