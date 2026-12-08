# AMD64-R1 E1 · виправлення для повторного незалежного ревю

База `dac80b946d13be64b711ed9e537680a576e4c452`, parent `53af62d2ab18964b43306c181766287ddccef1ec`, tree `c75eeaeec8d6a9307be50b3c60b25cf3e72b3b61`. [Попереднє ревю](https://github.com/ok-ucu/gnss-denied-uav-navigation/blob/1784f219f4edd8aa8b48178936077a2b59e1ec0c/evidence/amd64-r1-e1-author-independent-review/REVIEW_UK.md)

| Finding | Результат |
|---|---|
| Branch identity | Розрив між документом і gate збережено як відкрите рішення допуску. Регресія підтверджує відмову чинного launcher guard на сторонній назві. Gate не змінює політику branch і сам по собі ця регресія не доводить її дотримання в gate. |
| Heartbeat/TCP | Exit і структурований JSON перевіряються окремо. Відсутній, частковий чи недоступний TCP snapshot не може дати E1.7 PASS. Звіт зберігає неповні знімки; дискретні спостереження не є доказом безперервного покриття. |
| Фінальна ідентичність | Повна перевірка живої ідентичності повторюється наприкінці. Drift та відсутній хеш відхилено, суперечливі повторні записи роблять доказ неповним. |
| DataFlash | Відсутній DSF має NOT TESTED. Некоректна схема або значення PARM/DSF зберігає діагноз і FAIL парсера. Неповний доказ не присвоює PASS критеріям E1.4/E1.7, формується E1_RESULT. |
| Cleanup | Timeout на Compose up або на первинному inspect залишає cleanup NOT TESTED і записує результат read-only інвентаризації. Без підтверджених ID stop не викликається. Для відновлення ідентичності після втрати відповіді потрібне окреме рішення. Фактичного цільового витоку не встановлено. |

Оригінальний репродуктор до виправлення відтворив усі п’ять аномалій, exit 0. Після виправлення exit 1 на першому assert, бо він очікує помилковий PASS без DSF. Еквівалентні сценарії в нових тестах перевіряють коректні статуси, створення звіту та контрольний повний mock-запуск. Усі Docker-виклики в цих сценаріях підмінено.

- [26 авторських тестів до](before-unit.log) і [26 після](after-unit.log) — PASS.
- [13 цільових регресій](after-review-regressions.log) і [39 разом](after-combined.log) — PASS, 0 FAIL, 0 ERROR, 0 SKIP.
- [Оригінальний репродуктор](reproduce_review.py) · [До](before-reproduce.log) · [Після](after-original-reproduce.log).

Команди виконано з кореня worktree. Аргумент `-p` для початкового набору — `test_e1_gate.py`; до змін використано `test_*.py`, що тоді знаходив лише цей набір. Окремий набір — `test_review_corrections.py`.

```sh
python3 -B evidence/amd64-r1-e1-corrections/reproduce_review.py
python3 -B -m unittest discover -v -s integration/e1_gate -p 'test_e1_gate.py'
python3 -B -m unittest discover -v -s integration/e1_gate -p 'test_review_corrections.py'
python3 -B -m unittest discover -s integration/e1_gate -p 'test_*.py'
```

Е2 залишається окремим питанням. Історичний V9 використовував camera.parm, AMD64-R1 — externalnav.parm. Зміни не зачіпають parameter profiles, production launcher, admission, forwarding або критерії Е3–Е5. Потрібне повторне незалежне ревю. Цільовий Е1 — NOT TESTED. Phase 1 — HOLD.
