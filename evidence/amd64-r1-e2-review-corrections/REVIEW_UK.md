# AMD64-R1 Е2 · виправлення структурованого доказу E2.3

База `90b437a31eb253bb74c19f6d7a87533355f2c2e2`, tree `e3b769f2f93ee8359b1c1ab1b7d56a5e5349e3ed`. [Авторський intake та первинний репродуктор](https://github.com/ok-ucu/gnss-denied-uav-navigation/tree/895ffd1e95e9384259597ff8a04bf810e23a721e/evidence/amd64-r1-e2-author-intake)

До виправлення 62 дублікати давали PASS, а `checks: null` спричиняв TypeError. Тепер E2.3 вимагає структуровані записи з унікальними іменами й статусом PASS або FAIL. Лише повний точний набір 62 очікуваних ID може дати PASS. Пошкоджена, неоднозначна або неповна структура дає NOT TESTED із причиною. Валідний запис FAIL без структурної неоднозначності дає FAIL. Перелік ID звірено з опублікованим SOURCE_RESULT.json V9 без повтору його історичних перевірок. Mock сценарій підтвердив запис E2_RESULT.json при `checks: null`.

- Первинний репродуктор на базі — exit 0 з обома відтвореними дефектами. [Вивід](before.log)
- Незмінений репродуктор після виправлення — exit 1 на старому assert, який очікує помилковий PASS. [Вивід](after-original.log)
- Ті самі два fixtures з очікуванням NOT TESTED — exit 0. [Вивід](after.log)
- Повний офлайн-набір — 68 PASS, 0 FAIL, ERROR, SKIP. 64 попередні тести, включно з приведеним до фактичних ID fixture, і 4 нові тести з підсценаріями. [Вивід](all-tests.log)
- [Звірка контракту 62 ID](criterion-contract.log) · [Оригінальний репродуктор](reproduce-original.py) · [Після виправлення](reproduce-fixed.py)

```sh
PYTHONPATH=integration:integration/e1_gate python3 -B evidence/amd64-r1-e2-review-corrections/reproduce-fixed.py
PYTHONPATH=integration python3 -B -m unittest discover -v -s integration/e1_gate -p 'test_*.py'
```

`22ac0b198531a491c7eab1be7b8d0d3d50f5651c` збережено в окремій fix-гілці. Цей коміт не інтегровано в авторський маршрут. Зміни коду обмежено функцією source_checks, переліком ID та тестами. Цільові Е1 і Е2 — NOT TESTED. Phase 1 — HOLD.

Запит рецензенту: підтвердити точність набору ID, обробку дублікатів і схеми checks та збереження E2_RESULT.json за відсутнього або некоректного доказу. Runtime-погодження залишається окремим.
