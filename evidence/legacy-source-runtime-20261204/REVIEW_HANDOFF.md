# DISARMED source-only handoff

**Source-only startup COMPLETE. Phase 1 HOLD.**

| Ідентичність | Значення |
|---|---|
| Source | `gazebo-sitl-integration`, `1fb0afd39e39d661accaa90d135f3fdb23d0da7b` |
| Launcher SHA-256 | `b2e68a53acc2a2d5045c2bfca28e7a29eca9f44a334ac32a2d4995baba3cc416` |
| World SHA-256 | `35369d7a179e5eb3a190fbb0747b06c49c4a61fb382ff5a45ef48b168ad47b4a` |
| Camera image ID | `gnss-phase1-camera:linux-gpu` · `sha256:1653eb3241db282628fab9a528328aede57d556c0f16bdaa3e0d7ef3c49faed9` |
| SITL image ID | `gnss-phase1-sitl:linux-gpu` · `sha256:9fd0c162fa51496d6456fb52001307e56030bf5ed325755a2797e5661435784a` |

[RUNTIME_STATUS.md](RUNTIME_STATUS.md) і [машинний результат](evidence/SOURCE_RUNTIME_RESULT.json) фіксують startup і cleanup PASS. Повні stdout/stderr містять завершення. TCP і JSONL засвідчують 5 DISARMED heartbeat до та 4 після перевірок, BAD_DATA=0 у двох вікнах. TCP містить також штатні повідомлення симулятора з координатами його заданого SDF/SITL дому.

У публікаційній копії локальний префікс шляхів замінено на `<WORKSPACE>`. Вилучено запис про особу, яка погоджувала запуск, допоміжні скрипти та дубль SDF. Оригінальні журнали й TCP зберігаються в локальному пакеті. Файли TCP тут побайтово ідентичні оригіналам.

## Наступний етап VIO validation

- Отримати окреме погодження на штатний DISARMED OFF/ON/OFF із `--probe` та новим run ID. Зберегти чинні admission checks. Стенд source-only уже прийнято, новий launcher застосує свої обов’язкові стартові перевірки під час нового прогону.
- Зібрати незалежний ROS observer, нативні camera/IMU/clock і IPC traces, переходи gate, спостереження DISARMED та cleanup. Застосувати критерії `integration/VIO_SOURCE_PROBE.md`: 10/60/10 с, readiness до 10 с, щонайменше 50 с спостереженої роботи, точна звірка публікацій з незалежним приймачем і межа 500 мс з урахуванням хвоста. Зберегти штатні age/frame/covariance та clock checks. Live fault injection і restart safety мають окремий статус.

## Окреме ревю MAVROS transport

- Вибрати й окремо погодити точний amd64 transport image, firmware та TIMESYNC overlay provenance. Локальні кандидати `gnss-phase1-mavros:linux-gpu` (`sha256:24bb7bb83a97e900fdf9a0b2c932101c70cb06c17bb4c5aeb7cfb9bc000e2af7`) і `gnss-p1-transport-amd64:fusion-build01` (`sha256:eeba41819880d63018915092d383c5fc6d0a327ec7d230ebe349669975685aaf`) мають MAVROS 2.16.0. Історичний transport pin відсутній і лишається чинним.
- Підтвердити clock/TIMESYNC та безперервну доставку в обидва ізольовані capture wire channels після погодження. Окремо лишається чинною вимога final wire permission deadline. Forwarding до FCU потребує окремого дозволу і повного проходження відповідних перевірок.
