# Legacy v9 · інженерний handoff

**Phase 1 HOLD. Runtime BLOCKED.** Обидва локальні review-коміти чисті. Зміни збережено побайтово на базі `48856211a535a7a46e340b032a9aaf0d085a48bb`. Перед комітом і після нього Git tree збігся з незалежно перевіреним деревом. Merge і push не виконувалися.

| Гілка | Commit | Tree | Тест на чистому дереві |
|---|---|---|---|
| review/legacy-v9-no-derotation-20261206 | `4d12cbbdee58192d2fb886992c558ee764ca3cc1` | `d879d5918d720abf2c5baf084b24f2770257c72e` | PASS 1/1, exit 0 |
| review/legacy-v9-derotation-20261206 | `83e47b301feb7693b60659d331365a32d85d71ea` | `77d5bea7d233fdb9d22738a6ff594a7f5bd0a131` | PASS 1/1, exit 0 |

Оригінальний `test_heartbeat_witness.WitnessAdmissionTests.test_shell_dispatch_precedes_prerequisites_and_preserves_legacy_body` повторно виконано на CPython 3.12.3 в наявному образі `sha256:1653eb3241db282628fab9a528328aede57d556c0f16bdaa3e0d7ef3c49faed9`, без мережі, з read-only mount. Чистоту перевірено до й після тесту. Попередній FAIL пояснюється порівнянням overlay з базовим HEAD. Нових дефектів ця вузька перевірка не виявила. Повні офлайн-набори не повторювалися. Сирі результати — `candidate-clean-identity.log`, `derotation-clean-identity.log`; Git — `final-v9-identities.log`.

## Порівняння і вимоги ревю

Відносно `origin/main` `abd4a52b6d972b14e88652e87a7dae3cff39d5d3` варіант із derotation змінює шість файлів у `integration/`. Варіант без derotation змінює вісім, зокрема прибирає derotation із QualityGate та його тести. Між самими кандидатами відрізняються три файли: `run_vio_stream.py`, `vio_quality_gate.py`, `tests/test_vio_quality_gate.py`. Гілки від старішої бази не містять пізніших матеріалів review/evidence на main. Повний diffstat у `final-v9-comparison.log`.

- Відносно спільної бази перевірити зміну віку публікації 180→157 мс і поширення цього контракту на per-publication check. Це вже присутнє в поточному main. Окремо перевірити розширення тривалості 60–300 с, похідні timeouts, witness bounds і достатність evidence при довгому capture.
- Для спільних v9 змін перевірити свіжість на обох межах IPC, порядок batch, memory/backlog bounds, збереження першого fault та exit status після аварії. Перевірити cleanup з unreaped leader і живими членами групи. Два історичні defect repro вже PASS.
- Окремо переглянути вплив rolling windows, incremental IMU, clock deferral, 3-мс flush і gen-2 GC на latency, CPU та пам'ять під підтримуваними квотами. Для derotation потрібне окреме рішення щодо змін рішень QualityGate на ротаціях і translation. Історичний trigger vioprobe4 UNKNOWN.
- До будь-якого ізольованого DISARMED запуску потрібне окреме погодження точного коміту, образів і взаємодії лише з локальним приймачем, із чинними admission checks. Попередні одноразові допуски не охоплюють v9. Нового runtime виконання немає.

## Дванадцять авторських звітів v9

Ідентичність N — авторські `cand9` / база 48856211 + патч SHA-256 `7f99a193d7b825e064a7862042c3c5767bad50b256445b4ad8217f33599dddc3`. Ідентичність D — авторські `cand9-derot` / та сама база + патч `97e1edabb8d57a0da3779a235deb23ffa89b070f074b0fa98928887cd7faedf2`. Прив'язка за `run_matrix5/6/7.sh` та `tree-cand9*.txt`. Це авторські Podman-прогони. Окремий runtime digest розгорнутого дерева відсутній в цих результатах, а локальні коміти створені після них.

| Run | Джерело | Авторський SOURCE_RESULT | Невдалі критерії |
|---|---|---|---|
| 20261206-v9cand1 | N | 62 PASS | — |
| 20261206-v9cand2 | N | 62 PASS | — |
| 20261206-v9cand3 | N | 62 PASS | — |
| 20261206-v9cand200 | N | 62 PASS | — |
| 20261206-v9cand300 | N | 62 PASS | — |
| 20261206-v9derot1 | D | 62 PASS | — |
| 20261206-v9derot2 | D | 62 PASS | — |
| 20261206-v9candcpu2 | N | Ранній результат, 3 FAIL | collection_exits_and_cleanup, phases_complete, complete_parseable_evidence (after) |
| 20261206-v9candcpu2b | N | Ранній результат, 3 FAIL | collection_exits_and_cleanup, phases_complete, complete_parseable_evidence (after) |
| 20261206-v9candcpu2c | N | Ранній результат, 3 FAIL | collection_exits_and_cleanup, phases_complete, complete_parseable_evidence (after) |
| 20261206-v9cpu2recheck1 | N | 60 PASS, 2 FAIL | publication_availability (1.275835 с), subscriber_availability (1.275188 с) |
| 20261206-v9cpu2recheck2 | N | Ранній результат, 3 FAIL | collection_exits_and_cleanup, phases_complete, complete_parseable_evidence (after) |

Оригінали всіх дванадцяти — `extracted/changed-files-20261206/evidence/rog/runs/<run>.tar.gz` та `run-<run>.out`. Попередній розбір `author-run-inventory.log`. Повний оригінальний ZIP із цими файлами також у `/home/solomiia/visual/ARCHIVE_VALIDATION_20261206.zip`.
