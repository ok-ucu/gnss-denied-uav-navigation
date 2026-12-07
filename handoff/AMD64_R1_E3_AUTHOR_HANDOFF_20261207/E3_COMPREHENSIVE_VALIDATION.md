# AMD64-R1 Е3 · комплексна офлайн-валідація

**Е3 — BLOCKED. Цільові критерії — NOT TESTED.** Підтверджено історичні 7/7 TIMESYNC і виправлено локальні дефекти офлайн-аналізу. Актуальна штатна clock-only процедура R1 не знайдена в оглянутих refs та коді. Phase 1 — HOLD.

## Вимоги та ідентичності

Вихідний source `01607800af9d2851cea59746abf7f93b672bc298`, tree `ea162f2fbe5e646ba74e3684265c0eca19ed21bb`. [Авторські Е3 критерії](https://github.com/ok-ucu/gnss-denied-uav-navigation/blob/01607800af9d2851cea59746abf7f93b672bc298/integration/e1_gate/AMD64_R1_DECISIONS_UK.md#L103-L114) · [Матриця критеріїв](E3_VALIDATION_MATRIX.csv) · [Git-ідентичності](git-identities.log).

Автор вимагає clock-only без vision egress, runtime maps та SHA-256 overlay, ≥3 applied anchors, ≥10 незалежних native FCU brackets, flags 1/0, freshness ≤200 мс, uncertainty ≤20 мс, відсутність екстраполяції та блокування після reset до нових anchors. Потрібні окремі лічильники дозволених повідомлень, нуль VIS* у DataFlash при VISO_TYPE=1, докази E1.2/E1.3/E1.6/E1.8 тієї ж сесії та 3 прогони плюс один ≥200 с. Актуальні Е1 і Е2 PASS потрібні перед Е3 за пізнішим [авторським рішенням Е2](https://github.com/ok-ucu/gnss-denied-uav-navigation/blob/01607800af9d2851cea59746abf7f93b672bc298/integration/e1_gate/AMD64_R1_E2_DECISION_UK.md).

## Історичний TIMESYNC

Перевірено кожну пару result/log, 54 записані відповіді для кожного сценарію, offsets у ns, незалежні wire counts і відсутність повторів wire timestamps у кожному потоці. Вивід сценарію містить ті самі поля, що result.json, за винятком детального списку timesync_statuses, який збережено в JSON. Джерело `53af62d2ab18964b43306c181766287ddccef1ec`, evidence `b410cdb8d62a9b330577ff3a407eb1cb9e316693`. [Первинні файли](https://github.com/ok-ucu/gnss-denied-uav-navigation/tree/b410cdb8d62a9b330577ff3a407eb1cb9e316693/evidence/legacy-mavros-timesync-pass-20261206/final-replay) · [Сирий перерахунок](historical.log) · [Перевірка локального ZIP](archive.log)

| Сценарій | Історичний результат | MAVROS child exit | max abs offset, мс | pose/speed wire |
|---|---|---:|---:|---:|
| minus | PASS | 0 | 0 | 20/20 |
| zero | PASS | 0 | 0 | 20/20 |
| plus | PASS | 0 | 5 | 20/20 |
| jitter | PASS | 0 | 5 | 20/20 |
| drift | PASS | 0 | 5 | 20/20 |
| domain | PASS | 0 | 5 | 20/20 |
| reset | PASS | 0 | 5 | 14/14 |
| bad_domain | Очікувана відмова | 0 | 5 | 20/20 |

Launcher, diagnostic і контейнер завершилися exit 0. Позитивні probe-команди мусили повернути 0, а негативна 2, інакше wrapper завершив би suite помилкою. Це випливає з керування кодами у `check_timesync.sh` та збереженого suite. Окремих sidecar exit для кожного позитивного probe немає. Cleanup inspect exit 1 після видалення контейнера зафіксовано як очікуваний. Збережені MAVROS попередження не класифіковано як виправлені.

Transport image `sha256:eeba41819880d63018915092d383c5fc6d0a327ec7d230ebe349669975685aaf` та overlay `0439624d0179d51e9f1996e9defafffd8790881d31057caf4ce2787450b77f83` збігаються з маніфестом. Історичний container inspect має network none. Launcher звіряв хеш встановленої бібліотеки, а всі вісім консолей містять `Plugin sys_time_patched initialized`. Це історичний запуск plugin. Цільовий доказ хешу реально відображеної у /proc/maps бібліотеки відсутній.

У reset шість timestamps позначено як blocked і не знайдено у wire; потім зафіксовано explicit new-reference initialization. Wire reset counters `[0]`. Синтетичний replay локального guard не доводить блокування цільового FCU mapping до нових native anchors. У негативному сценарії відхилено clock-domain verdict, хоча 20/20 vision повідомлень є в ізольованому wire. Цей replay не засвідчує нуль vision актуального interlock.

## Clock evidence та виправлення

Старий V9 applied CSV має 5 119 дев'ятипольових рядків з flags (1,0), монотонним host_ns і максимальним host interval 1512.484487 мс. ROS clock має 31 388 записів з нестрого монотонними simulation labels. Це історичний source-only, без незалежних native FCU brackets того ж цільового runtime. Інтервал між host-записами не є виміром target freshness. Офлайн clock fit завжди зберігає HOLD і не атестує transport uncertainty. Формат CSV було перевірено як історичний артефакт, майбутнього цільового schema validator не створювали.

Виявлено необроблені помилки для відсутніх файлів, JSON null, пошкодженого JSON та нульового або суперечливого host span. Виправлено лише `analyze_navigation_clocks.py` і `matched_physics/analyze_clock_evidence.py`: діагностичні JSONL перевіряються на структуру, дубльовані ключі, обов'язкові числові поля, порядок host timestamps. Некоректний доказ повертає структурований HOLD / NOT TESTED із причиною. Вихідні clock mapping, runtime, критерії та пороги не змінено. [До](before.log) · [Після](after.log) · [Репродуктор](reproduce.py)

Цільові класи `ClockMetadataTests` та `AppliedClockTests`: **12 PASS, 0 FAIL, 0 ERROR, 0 SKIP**, exit 0, серед них 3 нові тести. Історичний перерахунок і перевірка ZIP exit 0. [Журнал](targeted-tests.log)

## Залишкові передумови

Розділ 5 авторського документа описує майбутній R1 clock-only route. `launch_phase1.py` у базі містить vision-ingress режим, а погодженого clock-capture-only entry point не знайдено. `AppliedClockMapping` зберігає чинну перевірку firmware provenance. Потрібні підтримуваний штатний маршрут з належним незалежним ревю, фактичні PASS Е1 і Е2 на точних погоджених ідентичностях, окремий допуск Е3 та запланована серія з повними same-session доказами матриці. Цільовий runtime не запускався.
