# Повнота і межі публікації

До пакета додано три попередньо локальні журнали `phase-before.log`, `phase-after.log` і `resolution-tests.log`. З наданого blocker ZIP включено вісім файлів, їхній вихідний маніфест перевірено. Репозиторні джерела й точні хеші матеріалів наведено в MANIFEST.json.

GitHub містить SOURCE_RESULT, первинні publisher/receiver, heartbeat, сенсорні, worker/IPC, cleanup та container logs у межах компактного обсягу. Точні джерела повного V9 і старих доказів залишаються в індексі. ZIP додатково містить такі великі або бінарні первинні матеріали:

- `e2/raw_logs/V9/run/evidence/source-probe/disarmed-after/tcp.bin` · 105 байтів. Джерело `08ed82ed1d2b825c66fc4cd2df8a4b2bef9149f8:evidence/legacy-v9-runtime-pass-20261206/runtime/run/evidence/source-probe/disarmed-after/tcp.bin`.
- `e2/raw_logs/V9/run/evidence/source-probe/disarmed-before/tcp.bin` · 205 байтів. Джерело `08ed82ed1d2b825c66fc4cd2df8a4b2bef9149f8:evidence/legacy-v9-runtime-pass-20261206/runtime/run/evidence/source-probe/disarmed-before/tcp.bin`.
- `e2/raw_logs/V9/run/evidence/source-probe/native.jsonl` · 10688190 байтів. Джерело `08ed82ed1d2b825c66fc4cd2df8a4b2bef9149f8:evidence/legacy-v9-runtime-pass-20261206/runtime/run/evidence/source-probe/native.jsonl`.
- `e2/raw_logs/V9/run/evidence/source-probe/source/capture_meta.json` · 4203304 байтів. Джерело `08ed82ed1d2b825c66fc4cd2df8a4b2bef9149f8:evidence/legacy-v9-runtime-pass-20261206/runtime/run/evidence/source-probe/source/capture_meta.json`.
- `e2/raw_logs/V9/run/evidence/source-probe/source/clocks.jsonl` · 4517488 байтів. Джерело `08ed82ed1d2b825c66fc4cd2df8a4b2bef9149f8:evidence/legacy-v9-runtime-pass-20261206/runtime/run/evidence/source-probe/source/clocks.jsonl`.
- `e2/raw_logs/V9/run/evidence/source-probe/source/imu.jsonl` · 15543314 байтів. Джерело `08ed82ed1d2b825c66fc4cd2df8a4b2bef9149f8:evidence/legacy-v9-runtime-pass-20261206/runtime/run/evidence/source-probe/source/imu.jsonl`.
- `e2/raw_logs/V9/run/evidence/source-probe/source/native_imu.jsonl` · 9944959 байтів. Джерело `08ed82ed1d2b825c66fc4cd2df8a4b2bef9149f8:evidence/legacy-v9-runtime-pass-20261206/runtime/run/evidence/source-probe/source/native_imu.jsonl`.
- `e2/raw_logs/V9/run/evidence/source-probe/source/poses.jsonl` · 7163153 байтів. Джерело `08ed82ed1d2b825c66fc4cd2df8a4b2bef9149f8:evidence/legacy-v9-runtime-pass-20261206/runtime/run/evidence/source-probe/source/poses.jsonl`.
- `e2/raw_logs/V9/run/evidence/source-probe/source/stages.jsonl` · 3374344 байтів. Джерело `08ed82ed1d2b825c66fc4cd2df8a4b2bef9149f8:evidence/legacy-v9-runtime-pass-20261206/runtime/run/evidence/source-probe/source/stages.jsonl`.
- `e2/raw_logs/V9/run/state/fcu/logs/00000001.BIN` · 3842048 байтів. Джерело `08ed82ed1d2b825c66fc4cd2df8a4b2bef9149f8:evidence/legacy-v9-runtime-pass-20261206/runtime/run/state/fcu/logs/00000001.BIN`.

Повні вкладені V9, авторські архіви, EKF3 і TIMESYNC ZIP збережено локально та проіндексовано з SHA-256 і розмірами в [ARCHIVE_INDEX.json](ARCHIVE_INDEX.json). Вкладення 828 MiB, повні набори BIN і Docker images не дубльовано. Збережені матеріали доступні з раніше опублікованих гілок або з зазначених локальних оригіналів. Піксельний checker fixture і непріоритетні дублікати всередині повного V9 runtime залишені в опублікованому оригіналі.

У доступних матеріалах немає цільового E1_RESULT із PASS, підтвердженого остаточного людського погодження для точного R1 або цільових R1 Е2 журналів. Окремий первинний журнал авторського прогону 26/26 не знайдено під час intake. У пакеті є власні офлайн-журнали. Приватні підписані дозволи, облікові дані та повні образи поза публікацією.
