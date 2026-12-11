# AMD64-R1 · політ F1: втрата vision, одне правило, GT-монітор

Статус: інженерна пропозиція розробника на питання оператора Q1–Q3 (D1–D3). Логіку latch interlock, durable-сховища, epoch 0 і final wire guard не змінено. Зміни в автоматі польоту й на шляху до FCU потребують незалежного рев'ю. Числа погодження (2 с, 5 с, 2 м) взято з питань оператора; власник допуску може їх змінити.

## Рішення

| Питання | Рішення |
|---|---|
| D1 / Q1: втрата vision 2 с і відновлення fusion | Дві різні перевірки. **dropout**: transport один раз у HOVER не пересилає до FCU вже перевірені пари протягом 2 с (відкидає, не ставить у чергу, не повторює). Interlock працює як завжди; для EKF це звичайна втрата vision. **loss**: хост зупиняє процес VIO у HOVER; interlock закривається, автомат одразу садить. Повторна авторизація в повітрі не потрібна |
| D2 / Q2: 5 с проти 0,5 с | Одне правило з двох умов. Interlock закрився (VIO, годинник, permission) → LAND одразу, як і раніше. Vision на FCU немає довше 5 с (будь-яка причина) → LAND і FAIL. Плановий розрив 2 с цієї межі не досягає. Виняток (рішення користувача 2026-12-11): закриття interlock під час уже розпочатого планового LAND на висоті FCU ≤0,5 м записується (`vision_lost_near_ground_during_land`), але не є FAIL — дія та сама, LAND триває, vision закритий |
| D3 / Q3: GT > 2 м наживо | GT не потрапляє в transport. Хостовий монітор `flight_monitor.py` читає `vio/stream.jsonl` (є і оцінка VIO, і `gt_ned`). Якщо горизонтальне відхилення VIO від GT (трансляцію знято в момент ARM) > 2 м у повітрі — єдина дія: SIGTERM процесу VIO, далі штатний шлях interlock → LAND. Збій самого монітора теж зупиняє VIO. Офлайн: EKF (XKF1) − GT > 2 м → FAIL |

## Що змінено в коді

| Файл | Зміна |
|---|---|
| `simulation_flight.py` | Профіль меж `f1` (geofence 2 м, зависання 60 с, загалом 180 с); `scenario_parameters` перевіряє сценарій у плані (`nominal`/`dropout`/`loss`, розрив < 5 с, після нього ≥10 с зависання, `gt_abort_m` ≤ 2 м); `FlightController.withhold` (одне вікно в HOVER), межа `FCU_VISION_GAP_S=5`, `interlock_closed` з винятком для LAND ≤`LAND_VISION_LOSS_MAX_ALT_M=0,5`; `decode_dataflash` читає BIN вбудованим `e1_gate/dataflash.py` замість `pymavlink` (на хості його більше не треба; на rog його й немає) |
| `phase1_transport.py` | У вікні dropout перевірений пакет не пересилається (`reason=withheld_by_dropout_plan`); `last_delivered` рахує лише справді переслані пари; `complete_forwarded_pairs` у польоті — теж; закриття interlock передається автомату через `interlock_closed`; `flight_result.json` записує утримані пакети і `land_vision_loss` |
| `run_simulated_flight.py` | `--profile`, `--scenario`, `--dropout-after-hover-s`, `--dropout-s`, `--loss-after-hover-s`, `--gt-abort-m`; PID-файл VIO; монітор; тривалості від профілю; сценарій loss успішний лише за підтвердженого LAND/DISARMED |
| `run_simulated_flight.py` (профіль `f1`) | VIO запускається з `--tolerate-single-rejection` (audit C2; рішення користувача 2026-12-11), прапорець пишеться в план (`vio_tolerate_single_rejection`) і в `configuration.json` джерела. Причина: на зльоті на ~0,29 м VIO відкидав 1 кадр (inliers), гістерезис готовності додавав ще 3 — watchdog 500 мс закривав interlock у CLIMB (2 з 11 зльотів на rog). Сам відкинутий кадр не публікується; друга відмова поспіль блокує |
| `flight_monitor.py` (новий) | Хостовий монітор: плановий loss, GT-abort, fail closed |
| `analyze_f1.py` (новий) | Офлайн-критерії F1.1–F1.6, результат `F1_RESULT.json` у корені прогону |
| `ekf3_dry_run.parm`, `e1_gate/AMD64_R1_MANIFEST.json` | `PLND_ENABLED 0` (рішення користувача 2026-12-11); у маніфесті оновлено `parameters.template_sha256` і SHA-256 `externalnav.parm`. Новий маніфест: прийняття E1–E5 на старому маніфесті до нього не переноситься |
| `tests/test_flight_f1.py` (новий) | План, вікно dropout, правило 5 с, виняток LAND ≤0,5 м, geofence 2 м, монітор, критерії, декодер |

## Критерії (`analyze_f1.py`)

| ID | Сценарій | PASS, якщо |
|---|---|---|
| F1.1 outcome | nominal, dropout | політ PASS, LAND і DISARMED підтверджено, монітор VIO не зупиняв |
| | loss | монітор зупинив VIO («planned VIO loss»), LAND і DISARMED підтверджено |
| F1.2 land reaction | loss | EMERGENCY_LAND ≤5 с після зупинки VIO |
| F1.3 planned dropout | dropout | є утримані пакети; рівно один розрив VISP > 0,5 с у повітрі, план −0,3/+0,5 с і < 5 с |
| F1.4 EKF | усі | від ARM до посадки немає ERR 16/17 з ECode ≠ 0 і повідомлень EKF variance/failsafe; nominal/dropout: ExternalNav не втрачено або IMU0 повернувся ≤5 с після першого нового VISP |
| F1.5 GT error | усі | EKF (XKF1, ядро 0) проти GT Gazebo, трансляцію знято на ARM: max ≤2 м (у loss — поки GT пише VIO) |
| F1.6 geofence | усі | зміщення GT і EKF від точки ARM ≤ `max_xy_m` профілю |

## Запуск

```bash
# Базовий DISARMED-прогін на ЦЬОМУ коміті, потім proof (pymavlink не потрібен)
python3 -B integration/launch_phase1.py --run-id 2026MMDD-f1base --execute --isolated-imu \
  --runtime-candidate <candidate.json> --gpu-mode nvidia --simulation-disarmed-vision --simulation-origin=<lat,lon,alt>
python3 -B integration/simulation_flight.py --run integration/phase1_runs/2026MMDD-f1base \
  --bin integration/phase1_runs/2026MMDD-f1base/state/fcu/logs/00000001.BIN
# Політ: --scenario nominal | dropout | loss; лише після окремого погодження польоту
python3 -B integration/run_simulated_flight.py --run-id 2026MMDD-f1a --runtime-candidate <candidate.json> --vio-dir vio \
  --fusion-proof integration/phase1_runs/2026MMDD-f1base/evidence/flight_fusion_proof.json \
  --origin=<lat,lon,alt> --profile f1 --scenario dropout --execute-simulation-flight
python3 -B integration/analyze_f1.py integration/phase1_runs/2026MMDD-f1a   # exit 0 PASS, 1 FAIL, 2 NOT TESTED
```

## Знахідка: точна посадка в профілі параметрів

`gazebo-iris.parm` ArduPilot вмикає `PLND_ENABLED 1`, `PLND_TYPE 3` (IRLock). У світі `iris_runway` маяка немає, тож LAND ~7 с висів на місці («PrecLand: Failsafe Measures») і лише тоді знижувався. На rog без виправлення:

- loss: 7–8 с без vision у повітрі → «EKF variance», ERR 16/17 до посадки (F1.4 FAIL);
- nominal і dropout: FAIL через watchdog VIO на ~0,26 м під час зниження (inliers 200 → 0).

Виправлення: `PLND_ENABLED 0` у `ekf3_dry_run.parm` (останній файл порядку завантаження, тож перекриває `gazebo-iris.parm`). Втрата ознак камерою перед самим торканням лишається (1 з 3 польотів після виправлення); її покриває виняток D2 для LAND ≤0,5 м.

## Перевірено на rog (не докази приймання)

Main `0c7fd42` + ця зміна, rog-образи в scratch-маніфесті (не докази приймання). E1 `20261211-e1p` на новому маніфесті параметрів — PASS. Фінальна серія на остаточному коді (базовий прогін `20261211-f6base`, 577 пар; proof зібрано без `pymavlink`):

| Прогін | Сценарій | Вердикт | Ключові числа |
|---|---|---|---|
| `20261211-f6nom` | nominal | PASS 7/7 | EKF−GT RMS 5,6 мм, max 12,6 мм; зміщення GT 1,8 см |
| `20261211-f6drop` | dropout 2 с на 20-й с HOVER | PASS 7/7 | розрив VISP 2,113 с, утримано 40 пакетів, ExternalNav не втрачено, EKF−GT max 4,3 см |
| `20261211-f6loss` | loss на 20-й с HOVER | PASS 7/7 | EMERGENCY_LAND через 0,379 с після зупинки VIO, без EKF failsafe до посадки, EKF−GT max 5,7 мм |
| `20261211-f6gt` | перевірка ланцюга GT-монітора (поріг 5 мм) | FAIL — очікувано | у HOVER 5,75 мм > 5 мм → SIGTERM VIO → EMERGENCY_LAND через 0,40 с, посадку підтверджено |
| `20261211-f5nom` | nominal | PASS 7/7 | втрату VIO на 0,035 м у LAND зараховано за винятком D2 |

До виправлень: без `PLND_ENABLED 0` loss давав «EKF variance» у повітрі, nominal/dropout — watchdog у LAND; без `--tolerate-single-rejection` 2 з 11 зльотів закінчувались watchdog у CLIMB (посадка щоразу безпечна). Повний набір тестів у контейнері physics: ті самі 17 FAIL / 3 ERROR (`test_heartbeat_e2e`, `test_heartbeat_witness`, `test_external_nav`, `test_vio_input_probe`), що й на чистому `0c7fd42`; нові 27 тестів проходять.
