# AMD64-R1 · рішення щодо Е3 (clock-only)

> **Рішення команди 2026-12-08:** файл погодження для запуску більше не потрібен. `--execute` запускає етап без `--approval`. Якщо файл передано, його прив'язка перевіряється як раніше. Технічні захисти gate (маніфест, чисте дерево, кандидат, ізоляція, ідентичність, DISARMED, нуль vision, cleanup) не змінено. Розділи нижче, що описують погодження, стосуються лише необов'язкового файлу.

Статус: інженерне рішення для підпису. Замінює розділ 5 і критерії Е3 в `AMD64_R1_DECISIONS_UK.md`.

## Статус ClockOnlyRoute

`ClockOnlyRoute` до цього коміту **не був реалізований** ні в одній ревізії. У першому рішенні (`AMD64_R1_DECISIONS_UK.md` §5) його лише описано як «наступний PR після Е1 PASS». Тому Codex правильно не знайшов його в коді. Без нього Е3 на amd64 закритий у коді: `AppliedClockMapping` (`physics_clock_mapping.py:23`) і `prepared_firmware_digest` (`phase1_transport.py`) приймають лише arm64 `PATCHED_SHA` або vision permit.

Цей коміт реалізує маршрут і штатну точку входу Е3.

## Що змінено в коді

| Файл | Зміна |
|---|---|
| `integration/clock_only_route.py` (новий) | `ClockOnlyRoute` допускає годинник лише для firmware, який gate атестував наживо в цій самій сесії (`/proc/1/exe` FCU). Перевіряє permit, run_id, firmware, `vision_egress=false` і `forwarding_enabled=false`. `ClockProbe` відображає мітки ROS `/clock` так само, як VIO-кадри: чекає на brackets, без екстраполяції, stale після 200 мс. Тим самим вимірює freshness і uncertainty і нічого не публікує |
| `integration/phase1_transport.py` | Нові опції `--clock-only-permit` і `--anchor-start-offset` (лише разом із clock-only). Clock-only несумісний з vision permit, flight, capture reference і fault file. У цьому режимі немає підписки на `/vio/odom` і epoch, тому немає шляху до vision. Кожен байт до FCU рахується за призначенням (`fcu_egress`). Новий файл `clock_only_result.json`. **Без нових опцій поведінка не змінюється**: ті самі пакети, той самий порядок |
| `integration/e1_gate/run_e3_r1.py` (новий) | Штатна точка входу Е3 |
| `integration/tests/test_clock_only_route.py` (новий) | 15 тестів, з них 4 end-to-end: справжній `phase1_transport.main()` у clock-only проти фейкового FCU на TCP 5760 |
| `integration/e1_gate/test_e3_r1.py` (новий) | 23 тести критеріїв і допуску |

Офлайн: 87/87 у `e1_gate` (з них 64 попередні, усі без змін) і 15/15 clock-only. Наявні тести transport (`test_phase1_pipeline`, `test_simulation_vision`, `test_simulation_flight`, `test_stage_latency`, `test_runtime_candidate`, `test_vio_latency_contract`) проходять так само, як до зміни. Наживо на Gazebo/SITL/MAVROS не запускалось.

## Штатна процедура Е3

Одна сесія, `phase1.compose.yaml` + NVIDIA overlay, сервіси `physics`, `fcu`, `transport`. VIO не запускається.

1. Допуск: маніфест за SHA-256, чисте дерево, кандидат = маніфест. Необов'язкове погодження `scope=E3`, якщо передано, має містити `e1_reference` та `e2_reference`.
2. `compose up physics fcu transport`. Ізоляція: physics і FCU як в E1.2, transport окремо (образ `eeba418…`, netns physics, `/tmp/patch_install` RO з кандидата, лише власні volumes run'у, без портів і GPU).
3. Перевірка, що образ transport імпортує interlock. Жива ідентичність FCU (E1.3). Лише після PASS пишеться `clock_only_permit.json`.
4. Міст `/clock` і MAVROS (`phase1_capture_mavros.yaml`, overlay). Через 10 с `/proc/<pid MAVROS>/maps`: відображений `libgnss_mavros_time_patch.so`, його inode і SHA-256 з namespace transport.
5. Основне вікно `--hold-s` (60 або 240 с): transport clock-only. Кожні 10 с знімок `/proc/net/tcp` FCU.
6. Reset: новий transport з поточної межі рядка `applied.csv`. Через 25 с `phase1_control.py reset`, mapping має latch'нутися. Потім ще один transport з межі після reset має знову пройти верифікацію на свіжих anchors.
7. Повторна жива ідентичність FCU, зупинка власних контейнерів за ID, DataFlash.

```bash
MANIFEST_SHA=$(sha256sum integration/e1_gate/AMD64_R1_MANIFEST.json | cut -d' ' -f1)
python3 -B integration/e1_gate/run_e3_r1.py --run-id 2026MMDD-e3a --manifest-sha256 "$MANIFEST_SHA" \
  --runtime-candidate integration/linux_gpu_runs/<candidate>.json \
  --approval ~/approvals/E3-AMD64-R1.json --execute            # 60 с; e3b, e3c так само
python3 -B integration/e1_gate/run_e3_r1.py --run-id 2026MMDD-e3long --hold-s 240 ...   # ті самі аргументи
# exit 0 PASS, 1 FAIL, 2 BLOCKED/NOT TESTED; результат у E3_RESULT.json
```

## Критерії одного прогону

| ID | PASS, якщо | Відповідає на |
|---|---|---|
| E3.1 admission | як у п. 1 процедури | — |
| E3.2 isolation | physics/FCU як E1.2, transport за п. 2 | ізоляція в тій самій сесії |
| E3.3 FCU live identity | E1.3 на початку і в кінці, PID 1 не перезапускався | ідентичність у тій самій сесії |
| E3.4 overlay | MAVROS відображає `libgnss_mavros_time_patch.so`, inode збігається, SHA-256 = `0439624d…` | фактично завантажений overlay |
| E3.5 clock mapping | основне вікно: verified, не latched, ≥3 applied anchors, ≥10 FCU brackets (SYSTEM_TIME). Probe: ≥max(100, 2×hold) прийнятих, stale+refused ≤2 %, max uncertainty ≤20 мс, max вік anchor ≤200 мс. Flags (1,0) і монотонність гарантує `AppliedClockMapping.feed` (latch при порушенні) | коректність синхронізації, freshness, uncertainty, без екстраполяції |
| E3.6 interlock | до FCU лише `TIMESYNC_PROBE`, `PARAM_REQUEST_READ`, `REQUEST_MESSAGE_SYSTEM_TIME`, `MAVROS_TIMESYNC` (окремі лічильники). `MAVROS_TIMESYNC > 0`, ≥10 рядків `/mavros/timesync_status`, vision 0, на 5760 рівно одне з'єднання, на 5762/5763 нуль | interlock і нуль vision |
| E3.7 reset | transport під час reset latch'ить mapping з причиною reset. Transport після reset верифікується на свіжих anchors | поведінка після reset |
| E3.8 DISARMED | у всіх трьох transport heartbeat > 0 і armed = 0, у DataFlash немає ARM | DISARMED |
| E3.9 DataFlash zero vision | як E1.7: `VISO_TYPE=1`, 0 `VIS*` | нуль vision на FCU |
| E3.10 parameters | як E1.4 | застосований R1 |
| E3.11 cleanup | як E1.8 | cleanup |

## Приймання Е3

**Е3 PASS = 3 прогони по 60 с і 1 прогін 240 с, кожен з E3.1–E3.11 = PASS.** Усі прогони на одному коміті й маніфесті. FAIL зупиняє серію. NOT TESTED можна повторити в межах `max_runs` (6).

Передумови: цільовий E1 PASS і серія E2 PASS. Без файлу погодження gate їх не перевіряє, тож запускати Е3 варто після E1 і E2 PASS. Якщо погодження передано, воно має містити `e1_reference` і `e2_reference`. Технічно E3 повторює в тій самій сесії всі перевірки E1, які стосуються стеку.

Що лишається історичним: TIMESYNC 7/7 із synthetic peer і перерахунок 12/12 — еталон поведінки MAVROS-overlay. Для приймання R1 вони не використовуються.

## Властивості interlock

Зміна `phase1_transport.py` торкається прийнятого interlock. Вона має дві властивості. Перша: без `--clock-only-permit` поведінка не змінилася, змінено лише виклики `tcp.sendall` на `send_fcu` з лічильником. Друга: clock-only не має жодного шляху до vision. Другу перевіряють тести `test_clock_only_excludes_vision_and_capture` і `test_clock_only_session_verifies_and_sends_no_vision`, а під час запуску — E3.9 (нуль `VIS*` у DataFlash). Незалежне ревю цього diff необов'язкове і проводиться лише на запит команди (`AMD64_R1_DECISIONS_UK.md` §7). Після нового коміту погодження E1/E2 треба переоформити на новий HEAD, бо gate прив'язує дозвіл до точного коміту. Ревю E1/E2 через це не повторюється.

## Відомі ризики першого запуску

- Образ transport `eeba418…` досі запускав лише TIMESYNC replay. Тому gate перевіряє імпорт interlock до старту і без нього дає BLOCKED.
- Reset світу Gazebo під час роботи SITL вже використовувався в `run_phase1_validation.py`. Якщо FCU після reset не відновиться, E3.7 дасть FAIL з доказами, без хибного PASS.
- RTF ≈0,5 (V9). Freshness міряється в host-часі, як і для VIO.
