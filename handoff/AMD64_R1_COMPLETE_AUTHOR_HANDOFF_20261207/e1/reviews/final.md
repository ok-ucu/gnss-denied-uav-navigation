# AMD64-R1 E1 · завершальне ревю Finding 3

**Finding 3 CLOSED. Технічний verdict щодо виправлень ACCEPTED.**

Перевірений source `fb952666de119f9c3a81f1ccecea5ac0a1b64ec0`, tree `4f19dd66a6083b5ab02660823c993bb904a399b4`. [Попереднє ревю](https://github.com/ok-ucu/gnss-denied-uav-navigation/blob/e8bef0509c81e4b3c365363f946a65212cdab89a/evidence/amd64-r1-e1-final-independent-acceptance/REVIEW_UK.md)

[Diff](https://github.com/ok-ucu/gnss-denied-uav-navigation/compare/2f4ba811d3011028f68e2a895d03fff5d128d03b...fb952666de119f9c3a81f1ccecea5ac0a1b64ec0) прибрав вибір першого рядка секції `exe_sha`. Парсер вимагає один рядок з валідним SHA-256 і шляхом `/proc/1/exe`. Помилка парсера зберігається у звіті, фінальна ідентичність не переходить у PASS.

Власний вузький прогін `PYTHONPATH=integration/e1_gate python3 -B -m unittest -v test_review_corrections.ExecutableDigestTests` дав **6/6 PASS**, exit 0. Окремо повторено оригінальний mock-контрприклад з єдиною заміною очікування з `('PASS', 0)` на `('NOT TESTED', 2)`. Два суперечливі SHA-256 у фінальному знімку дали:

```text
('NOT TESTED', 2) NOT TESTED ['ValueError: Expected exactly one executable digest row in exe_sha; found 2']
```

Архівні журнали підтверджують [44 попередні + 6 нових PASS](finding3-tests.log), [50 PASS, 0 FAIL, 0 ERROR, 0 SKIP разом](finding3-combined.log) та [хибний PASS до зміни](finding3-before.log). Повного набору в цьому ревю не повторювали.

| Finding | Статус | Підстава |
|---|---|---|
| 1 · Branch identity | CLOSED | Попереднє ревю. Перевірка власником допуску залишається обов'язковою. |
| 2 · Heartbeat/TCP | CLOSED | Попереднє ревю. |
| 3 · Final identity | CLOSED | Вузькі регресії і відтворений NOT TESTED для суперечливих фінальних digest. |
| 4 · DataFlash | CLOSED | Попереднє ревю. |
| 5 · Cleanup | CLOSED | Попереднє ревю в межах mock та синтетичного Docker fixture. |

Технічний verdict залишає людське погодження і runtime-допуск окремими рішеннями. Цільовий Е1 — NOT TESTED. Phase 1 — HOLD.
