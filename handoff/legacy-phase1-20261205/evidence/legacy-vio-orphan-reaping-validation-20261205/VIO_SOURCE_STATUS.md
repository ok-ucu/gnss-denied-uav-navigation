# DISARMED OFF/ON/OFF · orphan-reaping candidate · 2026-12-05

**VIO FAIL (58 PASS, 4 FAIL). Внутрішнє collection/cleanup PASS. Parent startup і container cleanup PASS. Загальний exit 1. Phase 1 HOLD.**

Рівно один прогін `20261205-vioprobe4` на `13867c4a2284def8a87dd1d71e250f99a7e1bff9` у чистому окремому клоні з необхідною гілкою. Звірено затверджені образи й SHA. Статус наданого погодження описано у `authorization.txt`. Попередні архіви збережено й перевірено за SHA-256.

| Метрика | Результат |
|---|---:|
| Capture | 60.002 с |
| Публікації / незалежно отримано | 240 / 240 |
| Ідентичність та порядок міток | PASS |
| Макс. wall прогалина публікацій / приймання, з хвостом | 6.816366 / 6.815850 с |
| ROS observer PID 597 | exit 0 |
| Gazebo / SITL | exit 0 / exit 0 |
| DISARMED sys=1 comp=1, BAD_DATA=0 | 5 перед probe, 4 перед OFF/ON/OFF, 5 після |

## Reaping

Підтверджено Docker HostConfig.Init=true і фактичний PID 1 `/sbin/docker-init`. `collection_exits_and_cleanup` PASS, `collection.exit=0`. Shell дочекався всіх чотирьох лідерів, 599, 597, 544, 494. Усі exit 0, примусового завершення не було. Останній in-container snapshot перед stop не містить жодного члена цих PGID і жодного STAT=Z. Обидва контейнери після штатного stop мали PID 0, без OOM. Повні snapshot, журнали та фінальні стани включено.

## Незмінений штатний verdict

- `worker_health` FAIL. `capture_meta.json`: worker PID 660, `worker_fault=true`, `failure="isolated IMU receiver closed/failed"`, `worker_stopped=true`, `queued_unconsumed_batches=32`, `queue_batch_bound=32`. Обмежена черга була заповнена на завершенні. Глибшу причину worker fault з цих кодів не встановлено.
- `no_recovery_or_imu_gap` FAIL. `source/summary.json`: один gap, нуль recoveries. `gate_transitions.json` фіксує перехід у blocked за sim t=73.1 с з причиною `isolated IMU receiver closed/failed`.
- `publication_availability` FAIL: 6.816366 с проти порога 0.500 с.
- `subscriber_availability` FAIL: 6.815850 с проти порога 0.500 с.

Точні checks і виміри в `evidence/source-probe/SOURCE_RESULT.json`. `terminal-status.jsonl` і повні Docker логи містять стан після teardown. Код, пороги й admission не змінювалися. Повторного прогону не було.
