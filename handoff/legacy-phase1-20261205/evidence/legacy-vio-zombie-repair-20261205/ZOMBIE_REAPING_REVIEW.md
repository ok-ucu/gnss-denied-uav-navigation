# Reaping у DISARMED VIO validation · 2026-12-05

**ACCEPTABLE FOR SEPARATE RUNTIME REVIEW. Phase 1 HOLD.**

Baseline `13906d34b42b6581a860918b19fb94d7f30ae4fc`. Candidate `13867c4a2284def8a87dd1d71e250f99a7e1bff9`, branch `fix/legacy-vio-orphan-reaping`, worktree `/tmp/legacy-vio-zombie-fix-20261205`.

## Історичний доказ і межі атрибуції

У `20261205-vioprobe3` source leader мав PID 595. Lifecycle metadata фіксує worker PID 649, `worker_stopped=true`, без worker fault. PID 648 уперше видно в одному знімку ресурсів із worker 649, після старту source 595. PID 648 залишився після виходу обох. Останні snapshots підтверджують єдиного члена PGID 595: PID 648, PPID 1, SID 595, STAT Z, COMMAND python3. У старому процесному sampling немає cmdline, PPID чи стану до reparenting. Тому creator, первісний PPID і точна роль 648 історично не підтверджені. `multiprocessing.resource_tracker` є обґрунтованим кандидатом, оскільки `integration/isolated_imu.py:117–127` використовує spawn context і примітиви multiprocessing, а `:200–216` чекає лише власний worker і drain thread.

Історичний `source-owned-before.json` задає physics `HostConfig.Init=null` і `exec gz sim`. Snapshot фіксує Ruby PID 1. На момент завершення probe вже встановлено, що цей PID 1 не зібрав PID 648. Після reparenting саме PID 1 мав зібрати статус adopted child. `integration/run_vio_source_probe.sh:44–65` коректно фіксує непідтверджену зупинку: `kill -0` лишається успішним для zombie-only PGID, SIGKILL не збирає zombie, а bounded wait не може зробити цей процес дочірнім для shell. Колектор вийшов із failure до остаточного зникнення групи, зовнішня зупинка контейнера відокремлена.

## Ізольоване відтворення

Pinned camera image `sha256:1653eb3241db282628fab9a528328aede57d556c0f16bdaa3e0d7ef3c49faed9`, network none, Ruby-sentinel замість симулятора. Перед виходом snapshot ідентифікує cmdline `multiprocessing.resource_tracker`, його PPID рівний source. Після join worker уже зібраний, tracker ще живий. Після виходу source tracker усиновлено PID 1 і він лишається у тому самому PGID/SID у стані Z. Це відтворено для normal exit 0, controlled SIGTERM exit 0 і genuine failure exit 7. З Docker init усі три кейси зберегли ті самі статуси, а source, worker і tracker були зібрані та група відсутня. Перевірено і PID-level absence, і PGID absence. Додатковий тест показав передачу SIGTERM через Docker init до Ruby зі збереженням контейнерного exit 23. Початковий тестовий fixture мав проблему зі встановленням multiprocessing Event усередині signal handler, тому `initial-fixture.log` зберігає його окрему відмову. Для основного A/B fixture використовує signal flag і встановлює Event з основного циклу.

## Мінімальна правка та регресії

`integration/linux_gpu/run_source_runtime.py:132–133` додає `init: true` лише в override physics контейнера isolated source runtime. Docker init збирає осиротілі процеси до перевірки порожньої групи. Існуючі cleanup, bounded escalation, status propagation та всі acceptance/admission checks залишаються чинними. ROS receiver repair збережено. Інших runtime/service конфігурацій не змінено.

- Compose render PASS: physics.init=true, fcu.init відсутній.
- `test_source_runtime` 23/23 PASS з перевіркою scope, ownership і failure при непідтвердженому cleanup.
- `test_source_cleanup` 7/7 PASS з bounded cleanup, примусовим завершенням як помилкою, реальним child reaping і збереженням стороннього процесу.
- `git diff --check` PASS. SHA-256 оригінального ZIP збігся.

Потрібен окремий дозвіл на точний SHA та один інтегрований DISARMED OFF/ON/OFF на тих самих погоджених образах. Перед стартом звірити ефективний physics.init і під час запуску зберегти PID 1, результат collection cleanup та, за потреби, фінальні процесні snapshots. Результат штатного `collection_exits_and_cleanup` на кандидатові **NOT TESTED**. Інтегрований прогін, merge і push не виконувалися.
