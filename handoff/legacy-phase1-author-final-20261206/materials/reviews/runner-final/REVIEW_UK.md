# Е1 synthetic runner · остаточне цільове ревю

**ACCEPTED для синтетичного runner. Phase 1 HOLD.** Ревю лише diff `568ee1a19de83af2d7c99a7357bdcdcf708f5882..67984266378aed122ea13b2745e57f51233eaa39`, tree `26a0d25509057e3ebe08f3abe6d55c4cc7a4117e`. Початкове ревю `05339f9c983e9cb74b954694fdcab3a0cf20a6b4`. Три файли runner, diff check PASS.

| Зауваження | Перевірка виправлення |
|---|---|
| Передстартова конфігурація | **FIXED.** `run_isolated.py:111–136,171–182`: `--no-healthcheck`, ефективний inspect до start, точні ID/image/name/label, mounts, volumes, command і isolation. `test_run_isolated.py:106` інжектує healthcheck, mount, inherited volume та identity mismatch, підтверджує відсутність start. |
| Неповний snapshot | **FIXED.** `run_isolated.py:139–153,191–206`: перевірка manifest SHA, ідентичностей, PID та обов'язкового process/isolation evidence перед diagnostic PASS. `test_run_isolated.py:124` інжектує лише PASS, неправильний image/digest і відсутній PID. Усі відхилено. |
| Суперечливий стан cleanup | **FIXED.** `run_isolated.py:94–108`: видалення окремо від terminal state; вимагаються PID 0, no OOM, no dead/error та exited 0 або створений, але не стартований ресурс. `test_run_isolated.py:138` відтворює неповний і суперечливий state, в обох випадках cleanup FAIL попри видалення. |
| Переривання під час stop | **FIXED** у перевіреному сценарії. `run_isolated.py:80–95,207–212` зберігає interruption як помилку і продовжує bounded reconciliation. `test_run_isolated.py:152` інжектує SIGINT і SIGTERM, підтверджує видалення та відсутність cleanup PASS. Переривання під час встановлення володіння або самого видалення може лишити cleanup непідтвердженим. |

Ці тести відтворюють еквівалентні сценарії нового контракту. Старий mock не використовував передстартовий inspect. Lost-create, ambiguous ownership, readiness/stop timeouts і streams перевірено чинними тестами. Команда `python3 -B -m unittest discover -s integration/e1_identity -p test_run_isolated.py -v` — **11 PASS, 0 FAIL, 0 SKIP**. Docker exit 0/1, штатне завершення й cleanup — збережені докази виконавця, без повторного запуску.

Цільовий Е1 — NOT TESTED. Ревю не надає runtime admission для інтеграції. Production launcher, admission і forwarding не змінено.
