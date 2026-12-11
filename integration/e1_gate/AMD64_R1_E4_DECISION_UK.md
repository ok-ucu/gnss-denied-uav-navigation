# AMD64-R1 · рішення щодо Е4 (capture-only)

Статус: інженерне рішення. Замінює критерії Е4 у `AMD64_R1_DECISIONS_UK.md` §4. Файл погодження необов'язковий (рішення команди 2026-12-08); технічні захисти gate не змінено.

## Чому Е4 був закритий у коді

Штатний capture-контракт `phase1_transport.py` без маршруту допускає лише прийнятого arm64-кандидата (`runtime_admitted`). Для amd64 `prepared_firmware_digest` відмовляв: «capture transport remains closed». `launch_phase1.py --execute` для native-кандидата заборонений. Маршруту capture-only для AMD64-R1 не існувало.

## Що змінено в коді

| Файл | Зміна |
|---|---|
| `integration/capture_only_route.py` (новий) | `CaptureOnlyRoute`: допускає лише firmware, яку gate атестував наживо в цій сесії (`/proc/1/exe` FCU), як `ClockOnlyRoute` для Е3. Окремий scope `amd64-r1-e4-capture-only`, permit `capture_only_permit.json`. Шляху vision до FCU немає |
| `integration/clock_only_route.py` | `validate_permit` приймає scope (типово clock-only, поведінка Е3 та сама) |
| `integration/phase1_transport.py` | Опція `--capture-only-permit`. Несумісна з vision permit, flight, clock-only, `--initialize-capture-reference` і fault file. **Без опції поведінка не змінюється.** З нею працює звичайний capture-ланцюг (VIO → interlock → MAVROS → перевірка wire), `fcu_allowed` пропускає до FCU лише TIMESYNC |
| `integration/phase1.compose.yaml` | Квота FCU `.2` → `1.0` CPU (див. «Відомі ризики»). Стосується всіх етапів на цьому compose, тож E1 і E3 повторюються на новому коміті |
| `integration/e1_gate/vio_session.py` (новий) | Спільна сесія Е4/Е5: чотири сервіси, ізоляція контейнера `vio`, renderer і виміряний mount, ground fixture, camera bridge, MAVROS, overlay, VIO з `--isolated-imu`, власна зупинка, DataFlash |
| `integration/e1_gate/run_e4_r1.py` (новий) | Штатна точка входу Е4 і критерії E4.1–E4.14 |
| `integration/e1_gate/test_e4_r1.py`, `integration/tests/test_capture_only_route.py` (нові) | Офлайн-тести критеріїв, permit, аргументів і наскрізний capture проти фейкового FCU |

## Штатна процедура Е4

Одна сесія, `phase1.compose.yaml` + NVIDIA overlay, сервіси `physics`, `fcu`, `vio`, `transport`.

1. Допуск: маніфест за SHA-256, чисте дерево, кандидат = маніфест.
2. `compose up` чотирьох сервісів. Ізоляція: physics/FCU як E1.2, transport як E3.2, `vio`: образ physics, netns physics, без GPU/портів/привілеїв, рівно `/opt/integration` RO, `/run/integration`, `/opt/vio` RO, том `phase1-control`.
3. Жива ідентичність FCU (E1.3), лише після PASS пишеться `capture_only_permit.json`.
4. Renderer preflight, виміряний gimbal mount (30 с), ground fixture, camera bridge, MAVROS, через 10 с overlay у `/proc/<MAVROS>/maps`.
5. Одне вікно capture: transport `main` (`--capture-only-permit`, власне сховище `/var/lib/phase1-guard/main`), observer, VIO. Після 30 с розгону — задеклароване вікно `--hold-s` зі знімком `/proc/net/tcp` FCU кожні 10 с.
6. Одразу після вікна — `phase1_control.py reset` на тому самому авторизованому потоці; transport працює ще 15 с. E4.6–E4.8 оцінюють дані до запиту reset, E4.9 — те, що після нього.
7. Повторна жива ідентичність FCU, зупинка власних контейнерів за ID (SITL stop protocol), DataFlash.

```bash
MANIFEST_SHA=$(sha256sum integration/e1_gate/AMD64_R1_MANIFEST.json | cut -d' ' -f1)
python3 -B integration/e1_gate/run_e4_r1.py --run-id 2026MMDD-e4a --manifest-sha256 "$MANIFEST_SHA" \
  --runtime-candidate integration/linux_gpu_runs/<candidate>.json --execute            # 60 с; e4b, e4c так само
python3 -B integration/e1_gate/run_e4_r1.py --run-id 2026MMDD-e4long --hold-s 240 ...   # ті самі аргументи
# exit 0 PASS, 1 FAIL, 2 BLOCKED/NOT TESTED; результат у E4_RESULT.json
```

## Критерії одного прогону

| ID | PASS, якщо |
|---|---|
| E4.1 admission | як п. 1 процедури |
| E4.2 isolation | п. 2 для всіх чотирьох контейнерів |
| E4.3 FCU live identity | E1.3 на початку й у кінці, PID 1 не перезапускався |
| E4.4 overlay | MAVROS відображає `libgnss_mavros_time_patch.so`, inode збігається, SHA-256 = маніфест |
| E4.5 mount preflight | `mount_status` PASS, є settled snapshots, max кут ≤1°, без сторонніх команд gimbal |
| E4.6 both channels | ≥max(100, 2×hold) mapped pairs; кожна публікація VIO у межах вікна дійшла до interlock; мітки odometry, mapped FCU і wire кожного типу строго зростають; обидва `VISION_POSITION_ESTIMATE` і `VISION_SPEED_ESTIMATE` валідні на wire для кожної пари (крім останньої, яка може бути в дорозі) |
| E4.7 freshness і gaps | вік публікації VIO ≤157 мс; transport freshness (ROS clock − acquisition при pairing) у [−5, 200] мс; uncertainty ≤20 мс; розриви odometry на interlock ≤500 мс від першої авторизації |
| E4.8 permission deadlines | кожен пакет на wire валідний, має свій ОРИГІНАЛЬНИЙ дедлайн із `mapping.jsonl` і перевірений до нього; вікно не latch'илося до планового завершення (`owner shutdown`) |
| E4.9 reset | reset latch'ить interlock; від latch або завершення reset (що раніше) жоден пакет не валідний. Пакети, отримані поки запит reset ще в дорозі, — це дані до reset. Якщо вікно latch'нулося до reset або не мало авторизованої пари — NOT TESTED |
| E4.10 zero vision egress | до FCU лише `TIMESYNC_PROBE`, `PARAM_REQUEST_READ`, `REQUEST_MESSAGE_SYSTEM_TIME`, `MAVROS_TIMESYNC`; `vision_sent_to_fcu=0`; жоден рядок wire не `forwarded_to_fcu`; MAVROS TIMESYNC > 0; на 5760 рівно одне з'єднання, 5762/5763 — нуль |
| E4.11 DISARMED | heartbeat > 0 і armed = 0, у DataFlash немає ARM |
| E4.12 DataFlash zero vision | як E1.7: `VISO_TYPE=1`, 0 `VIS*` |
| E4.13 parameters | як E1.4 |
| E4.14 cleanup | як E1.8 |

## Приймання Е4

**Е4 PASS = 3 прогони по 60 с і 1 прогін 240 с, кожен з E4.1–E4.14 = PASS**, на одному коміті й маніфесті. FAIL зупиняє серію; NOT TESTED можна повторити. Передумови: E1, E2 і E3 PASS на тому самому маніфесті.

## Властивості interlock

`--capture-only-permit` лише робить amd64-firmware прийнятною для clock-доказу, як clock-only в Е3. Решта ланцюга — штатний capture-контракт без змін: durable reference, epoch 0, original permission, final wire guard. Шляху vision до FCU немає: `fcu_allowed` пропускає лише TIMESYNC, а `simulation.forward` у цьому режимі відсутній. Це перевіряють тести `test_capture_only_excludes_forwarding_and_other_routes` і `test_capture_session_subscribes_vio_and_sends_no_vision`, а під час запуску — E4.10 і E4.12.

Вікно transport авторизується один раз у власному durable-сховищі. Reset перевіряється на тому самому потоці, тому другої авторизації в Е4 немає.

## Відомі ризики

- Без `--isolated-imu` VIO на rog втрачав готовність через `IMU watermark/alignment`, і watchdog interlock (500 мс) закривав вікно. Тому сесія завжди запускає VIO з `--isolated-imu`, як і задокументована процедура simulation fusion.
- RTF стенда впливає на частоту пар; поріг E4.6 (≥2 пари/с) узгоджений з Е3.
- Зависання фізики Gazebo довше ~0,4 с дає розрив кадрів понад 500 мс. Тоді VIO і interlock коректно закриваються, а E4.7/E4.8 дають FAIL. На rog так було один раз за ~60 с (кроки фізики 164 і 198 мс). Причина — квота CPU FCU: SITL `--model JSON` іде в lockstep із фізикою, а при `cpus: .2` FCU троттлився 18–39 разів по ~85 мс за прогін. У `phase1.compose.yaml` квоту FCU піднято до 1 CPU. Сесія записує `cpu.stat` усіх контейнерів (`cpu-stat-start-*`, `cpu-stat-end-*`).
- Друге вікно transport (нова авторизація) іноді latch'илося на першій парі («permission expired during conversion»). Через це reset перевіряється на основному вікні.
