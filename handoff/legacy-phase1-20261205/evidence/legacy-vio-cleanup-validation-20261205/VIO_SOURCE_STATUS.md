# DISARMED VIO validation · cleanup candidate · 2026-12-05

**SOURCE_RESULT.json FAIL (61 PASS, 1 FAIL). Parent startup PASS, container cleanup PASS. Launcher exit 1. Phase 1 HOLD.**

Один авторизований прогін `20261205-vioprobe3` на `13906d34b42b6581a860918b19fb94d7f30ae4fc` у новому чистому checkout на `gazebo-sitl-integration`. Погоджені image IDs звірено. Підставу погодження наведено в `authorization.txt`. Попередні ZIP `vioprobe1` і `vioprobe2` звірено за SHA-256. Жодного ретраю чи правок.

| Метрика | Результат |
|---|---:|
| Capture | 60.048 с |
| VIO публікацій / незалежно прийнято | 313 / 313 |
| Збіг міток і порядку | PASS |
| Максимальна прогалина публікацій з хвостом | 297.431 мс |
| Максимальна прогалина приймання з хвостом | 297.673 мс |
| Незалежний приймач PID 593 | exit 0 |
| Gazebo / SITL | exit 0 / exit 0 |
| DISARMED heartbeat, sys=1 comp=1 | 5 до probe; 4 до та 4 після OFF/ON/OFF; BAD_DATA=0 у всіх трьох вікнах |

## Єдина відмова

`collection_exits_and_cleanup` FAIL через `collection.exit=1`. `evidence/source-probe/cleanup.log` містить:

```text
Owned process group 595 required forced shutdown
Owned group 595 not confirmed stopped; skipping unbounded wait
pid=593 exit=0
pid=540 exit=0
pid=491 exit=0
```

Знімки всередині physics контейнера, зібрані до зовнішньої зупинки, фіксують лише одного члена PGID 595 у цей період: `PID=648 PPID=1 PGID=595 SID=595 STAT=Z COMMAND=python3`. Це завершений і незбираний zombie, видимий від першого знімка до остаточного `collection.exit=1`. Shell використовує `kill -0 -- -595` для перевірки існування групи, тому очікування не скінчилося успішно навіть після спроби SIGKILL. Намір чи виконання SIGKILL для живого процесу групи цими журналами не встановлено. Профіль source вказує PID 595, а `capture_meta.json` вказує worker PID 649. Збережений snapshot містить лише `comm`, тому точну функцію Python-процесу 648 не ідентифіковано.

Обидва Docker-контейнери після зовнішнього cleanup мали `Running=false` і `Pid=0`. Це не змінює verdict внутрішнього cleanup. Повний `evidence/source-probe/SOURCE_RESULT.json`, `process-snapshots.log`, heartbeat TCP/JSONL, stdout/stderr та кінцеві Docker-статуси збережено в пакеті. MAVROS і FCU forwarding не запускалися.
