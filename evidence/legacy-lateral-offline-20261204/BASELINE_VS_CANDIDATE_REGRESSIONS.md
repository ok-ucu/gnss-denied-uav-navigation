# Baseline проти archive candidate

Повний офлайн suite порівняно на одному CPython 3.14.4 у звичайному sandbox. A — чистий detached `f2afe82dcf1a06b4020a058749f7dade6845e323`. B — той самий Git HEAD з оригінальним archive diff та новими файлами. A виконано один раз тепер. Для B використано сирий результат попереднього прогону. Failures/errors рахуються як verdicts unittest, включно із subtests.

| Результат або причина | A | B | Висновок |
|---|---:|---:|---|
| Виконано тестів | 666 | 696 | Exit 1 в обох |
| Помилки імпорту pytest | 1 error | 1 error | `test_dataflash_time_adapter`, відсутня тестова залежність |
| Явні відмови IPC | 38 errors + 15 failures | 38 errors + 15 failures | `Operation not permitted` у fixture setup або вкладеному diagnostic report. Відмови охоплюють authenticated IPC, evidence/proxy tests і synthetic heartbeat scenarios |
| Ранній EOF під час bootstrap | 4 errors | 4 errors | `Synthetic bootstrap exited` у teardown fixtures. Чотири проходять у контейнері Python 3.12.3 з доступним локальним IPC |
| Injected exception не досягнуто | 2 failures | 2 failures | `interrupt` та `cleanup_exception` у teardown. Обидва вже на baseline. Проходять в обох контейнерних worktree після підключення Git identity |
| Git source identity | 0 | 1 failure | Очікуване відхилення незакоміченого shell hunk |
| GC threshold2 | 0 | 1 failure | Новий тест і новий механізм кандидата. Відтворено на 3.14.4, PASS на 3.12.3 |
| Разом | **17 failures + 43 errors** | **19 failures + 43 errors** | Збігаються всі 60 ідентифікаторів baseline та відповідні категорії |
| Skipped | 3 | 3 | Mac-only, вимога native/delegated cgroup, відсутній pinned upstream SDF |

Підрахунок і всі ідентифікатори є у `failure-matrix.log`. Базові симптоми самі по собі не встановлюють незалежного дефекту production-коду. У першому контейнерному A/B два teardown subtests залишилися FAIL. Той прогін монтував лише `integration/`, тому Git identity preflight не мав worktree. Його журнали збережено окремо, він не доводить дефект teardown.

## Цільовий A/B з Git identity і локальним IPC

`heartbeat-312-git-baseline.log` та `heartbeat-312-git-candidate.log`: усі **7/7** тестів класів `AuthenticatedIPCTests` і `TeardownTests` пройшли в обох worktree. Отже, шість симптомів teardown зі спільного sandbox-прогону не відтворюються з Python 3.12.3, локальним IPC та доступним Git. Ця перевірка змінила і версію Python, і умови виконання, тому не ізолює внесок кожної передумови.

Два додаткові тести у цій самій команді мають окремі verdicts. Synthetic normal scenario на baseline повернув `INCOMPLETE` з `Control/witness unchanged byte-prefix delivery not proven`, хоча heartbeat loss і cleanup PASS. Кандидат пройшов той самий testcase. Один прогін на кожному стані не доводить стабільність чи причинний зв’язок з патчем. Це окремий відкритий симптом baseline; класифікація sandbox відмов вище ґрунтується на їхніх власних діагностиках. У witness-тесті baseline пройшов порівняння Git-тексту, потім отримав `FileNotFoundError` для fixture `python.args` у контейнерному tmpfs. Кандидат зупинився раніше, на порівнянні Git-тексту. Для чистого witness dispatch використано окремий хостовий PASS.

## Launcher identity

`integration/tests/test_heartbeat_witness.py:62–79` звіряє поточний текст `run_vio_source_probe.sh` від Linux prerequisite marker до кінця із `git show HEAD:integration/run_vio_source_probe.sh`. Лише після рівності тест запускає witness-only dispatch із підставними командами. Незакомічений `cleanup()` лежить усередині порівнюваної області. A PASS і B FAIL в ізольованих порівняннях. Окремий deterministic zombie-leader fixture PASS. Ці результати підтверджують роботу вимоги source identity. Сам cleanup залишається кандидатом на окреме ревю. Тести, approved hashes і admission залишено як були.

Сирі логи: `baseline.log`, `suite.log`, `targeted-correct-path.log`, `witness-exact-baseline.log`, `witness-comparison-after.log` і `heartbeat-312-*.log`.
