# Виконані офлайн-перевірки

Фінальний запуск run-pytest.sh: **112 PASS, 0 FAIL, 1 SKIP, exit 0**, ще 30 успішних subtests. Python 3.14.4, pytest 9.2.0. Це host offline середовище для аналізу, допуском runtime Python воно не є. SKIP — тест шукає конкретний відсутній 20261115-eglcheck1 BIN. Окрема фактична DataFlash обробка використала наявні BIN.

Перша команда unittest дала 102 PASS і 1 помилку імпорту pytest, відсутнього на стандартному PYTHONPATH. Використано наявний локальний кеш pytest, нічого не встановлювали. Окремий targeted test_dataflash_time_adapter: 5/5, згодом включений до фінального набору. Результати між запусками не підсумовували.

Покриття: DataFlash export/parser, clock adapter з перевіркою домену й same-session, EKF3 readiness та bench diagnostics, innovation/timeout/health fixtures, covariance PSD і wire serialization, ENU/FLU↔NED/FRD, transport deadlines, reject/fault path, FCU receipt guard, reset safety, physical analysis на записах/fixtures. run-pytest.sh містить усі модулі, сирий вивід у pytest-all.log.

43 саме BIN файли прочитано через стандартний DFReader: один V9 поточний, один історичний SITL-запис, 41 історичних знімків з двох каталогів. Історичні current-fusion-N.BIN є знімками, їх не підсумовували як незалежні прогони. Команди в run-recorded.sh, хеші, типи, параметри, статуси, повідомлення і максимуми innovations у decoded.jsonl. Штатні dataflash_export.py для V9 та analyze_live_ekf.py для історичного bench завершилися успішно; їхні CSV/JSON і сирі журнали включено.
