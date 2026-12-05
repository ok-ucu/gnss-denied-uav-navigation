# OFFLINE VALIDATION FAIL

**Phase 1 — HOLD.** Незалежно перевірено 22 контрольні суми та зміст всіх файлів з архіву. База `48856211a535a7a46e340b032a9aaf0d085a48bb` підтверджена з origin/main. Оригінали та основний Git checkout збережено. Baseline 225 PASS, 0 FAIL, 1 SKIP. Candidate 257 PASS, 1 FAIL, 1 SKIP. Вісім архівних модулів пройшли. Під час додаткової перевірки кандидат відтворив дві проблеми, які блокують прийняття. Див. FAILED_TESTS.md.

## vioprobe4

Наявний запис доводить 154,423 мс wall span головного потоку при 0,328 мс thread CPU, останній прийнятий IPC sequence 12231 і кінцеву різницю 32. Перший writer fault, стан drain thread, тип GC події та exact worker exit code історично невідомі. CPython gen-2 GC → GIL stall → queue.Full є гіпотезою, а не встановленою першопричиною. Архів додає телеметрію для нового спостереження, але вона ще не перевірена в integrated runtime і може зависнути при помилці процесу. Спеціальні RTX 4090, RSS, 60–200 с та зовнішні стендові результати описані автором без первинних журнальних артефактів у ZIP. Вони UNVERIFIED в межах цього ревю. Пакет не містить заявлених зовнішніх stand-run скриптів або записів.

## До прийняття

Потрібно виправити порядок перевірки expiry, зробити читання telemetry bounded, переглянути зміну acceptance .180 → .157 с, Outbox і rolling retention, виділити derotation та Pi 5 GC policy в окреме ревю. Повторний integrated DISARMED прогін можливий тільки після окремого погодження точного кандидата, критеріїв і параметрів прогону. Вихідний shell identity guard лишається чинним. Встановлення pymavlink потрібне лише для пропущеної перевірки серіалізації. Старі три runtime repairs присутні. Unaccepted production overlay лишився незакоміченим. Merge/push і запуск симуляції не виконувалися.

Посилання: ARCHIVE_INVENTORY.md, COMPATIBILITY_REPORT.md, BASELINE_TEST_RESULTS.md, CANDIDATE_TEST_RESULTS.md, FAILED_TESTS.md, COMPLETE_DIFF.patch та сирі логи.
