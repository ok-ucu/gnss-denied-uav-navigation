# AMD64-R1 · рішення щодо Е5 (DISARMED vision ingress / fusion)

Статус: інженерне рішення. Замінює критерії Е5 у `AMD64_R1_DECISIONS_UK.md` §4. Числові пороги взято з §4 (пропозиція автора). Власник допуску може їх змінити до погодження Е5. Файл погодження необов'язковий.

## Маршрут

Наявний `--simulation-disarmed-vision` (`simulation_vision.py`):
- run-bound permit після інспекції Docker і процесів;
- явний EKF origin із readback;
- readback параметрів ExternalNav;
- final wire permission;
- лише `VISION_POSITION_ESTIMATE` / `VISION_SPEED_ESTIMATE` до FCU.

ARM, mode і польоту в цьому маршруті немає.

Gate `run_e5_r1.py` запускає маршрут у сесії `vio_session.py` (та сама, що в Е4) під маніфестом R1. Сесія містить:
- допуск E1;
- ізоляцію чотирьох контейнерів;
- живу ідентичність FCU;
- виміряний mount;
- overlay;
- SITL stop protocol;
- DataFlash.

Зміна в `simulation_vision.prepare_permit`: permit видається і для прогонів gate у `integration/linux_gpu_runs`, а не лише в `phase1_runs`.

## Dropout і відновлення без зміни interlock

Interlock за задумом закривається назавжди після втрати VIO понад 500 мс. Він також приймає лише epoch 0 і не авторизує повторно використане сховище. Тому dropout і відновлення в Е5 влаштовано так:

1. **Основне вікно.** Transport `main` працює у власному сховищі `/var/lib/phase1-guard/main`. Gate чекає, доки FCU-час від першого VISP пройде 10 с стабілізації та 120 с steady.
2. **Dropout.** Gate надсилає власний SIGTERM процесу VIO. Interlock latch'иться: залежно від того, що він побачить першим, з причиною «producer session/epoch reset» або «VIO availability watchdog». Transport завершується. Gate чекає підтвердженого завершення до 120 с, бо вікно `recovery` потребує тих самих портів.
3. **Пауза** 5 с.
4. **Відновлення.**
   - Новий сеанс VIO (epoch 0) і новий transport `recovery` у власному сховищі `/var/lib/phase1-guard/recovery` з тим самим permit.
   - Це нова авторизація, а не повторне відкриття latch.
   - Фактичний розрив vision для FCU охоплює паузу, розгін VIO і preflight transport (параметри, clock proof, origin). Його довжина записується в результат.

## Штатна процедура

```bash
MANIFEST_SHA=$(sha256sum integration/e1_gate/AMD64_R1_MANIFEST.json | cut -d' ' -f1)
python3 -B integration/e1_gate/run_e5_r1.py --run-id 2026MMDD-e5a --manifest-sha256 "$MANIFEST_SHA" \
  --runtime-candidate integration/linux_gpu_runs/<candidate>.json --execute
# --origin lat,lon,alt_m — типово home FCU з phase1.compose.yaml
# exit 0 PASS, 1 FAIL, 2 BLOCKED/NOT TESTED; результат у E5_RESULT.json
```

## Критерії

Вікна рахуються у FCU-часі (TimeUS DataFlash):
- steady = [перший VISP + 10 с, +120 с];
- dropout = найдовший розрив VISP після steady.

| ID | PASS, якщо |
|---|---|
| E5.1–E5.5 | як E4.1–E4.5 |
| E5.6 vision received | VISP і VISV > 0 (позитивний контроль свідка E1.7 на цій прошивці); у steady кожного ≥2/с і жодного розриву > 0,5 с |
| E5.7 ExternalNav | обидва ядра EKF3 (`IMU0`, `IMU1`) пишуть «is using external nav data» до steady; `EK3_SRC1_POSXY` = `EK3_SRC1_VELXY` = 6 у PARM |
| E5.8 innovations | у steady для кожного ядра XKF4 `SP` < 1 і `SV` < 1 у ≥99 % вибірок (≥10 вибірок). Немає ERR Subsys 16/17 з ECode ≠ 0, а також MSG «EKF variance» чи failsafe. Описово записуються max |innovation| XKF3 (IPN/IPE/IVN/IVE); роздільність логу 0,01, тож на нерухомому стенді вони читаються як 0 |
| E5.9 dropout / recovery | розрив vision ≥2 с; interlock `main` latch'ився не раніше dropout (причина не `owner shutdown`). EKF зафіксував втрату в розриві: «stopped aiding», або ERR 17 ≠ 0, або біти timeout pos/vel у XKF4 ядра 0. IMU0 знову «is using external nav data» ≤5 с після першого нового VISP. Вікно `recovery` без failure і з пересиланням |
| E5.10 ground truth | у steady похибка XKF1 (ядро 0, PN/PE) відносно GT Gazebo: RMS ≤0,3 м, max ≤0,5 м. GT береться з поля `gt_ned` у `vio/stream.jsonl`; VIO пише його наживо для кожного кадру, лише для оцінки. Час GT переводиться у FCU-час через `applied.csv` без екстраполяції; одна початкова трансляція |
| E5.11 interlock egress | до FCU лише дозволені E3 типи, плюс `SIM_SET_GPS_GLOBAL_ORIGIN` / `SIM_REQUEST_GPS_GLOBAL_ORIGIN` і vision через simulation route; armed = 0; на 5760 рівно одне з'єднання, 5762/5763 — нуль |
| E5.12 DISARMED | heartbeat > 0 і armed = 0 в обох вікнах, у DataFlash немає ARM |
| E5.13 parameters | як E1.4 |
| E5.14 cleanup | як E1.8 |

E5.6–E5.10 оцінюються лише за повного DataFlash: `log_parsed`, `log_no_drops` і `log_covers_checks` = PASS. Інакше вони NOT TESTED.

## Приймання Е5

**Е5 PASS = один прогін з E5.1–E5.14 = PASS** після Е4 PASS на тому самому коміті й маніфесті. FAIL зупиняє етап; NOT TESTED можна повторити.

## Перевірено на rog (не докази приймання)

Smoke наявного маршруту на amd64 (`launch_phase1.py --simulation-disarmed-vision --isolated-imu`, rog-образи):
- interlock: 579 повних пар за 60 с, origin підтверджено, failure немає;
- DataFlash: 579 VISP/VISV, обидва ядра «is using external nav data», SP/SV < 1 у всіх вибірках, PN/PE ±1,5 мм;
- після зупинки vision: «EKF variance» через ~8 с, «stopped aiding» через ~15 с.

Без `--isolated-imu` VIO втрачав готовність (`IMU watermark/alignment`), і watchdog закривав interlock.
