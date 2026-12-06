# Finding 3 · неоднозначний digest виконуваного файла

База `2f4ba811d3011028f68e2a895d03fff5d128d03b`. [Попереднє незалежне ревю та команда репродуктора](https://github.com/ok-ucu/gnss-denied-uav-navigation/blob/e8bef0509c81e4b3c365363f946a65212cdab89a/evidence/amd64-r1-e1-final-independent-acceptance/REVIEW_UK.md)

Парсер брав перший рядок `exe_sha`. Тепер секція має містити рівно один рядок з 64 малими шістнадцятковими символами і шляхом `/proc/1/exe`. Відсутній, пошкоджений чи зайвий рядок викликає `ValueError` з причиною. Ідентичний повтор також є неоднозначним за одноелементним контрактом.

- Незмінений репродуктор до зміни — `('PASS', 0) PASS []`, exit 0. [Вивід](finding3-before.log)
- Той самий репродуктор після зміни — `('NOT TESTED', 2)` і явне повідомлення про два рядки. Старий assert на хибний PASS дав exit 1. [Вивід](finding3-after-original.log)
- Той самий fixture зі зміненим лише очікуваним статусом — exit 0. [Вивід](finding3-after.log)
- 44 попередні та 6 нових тестів пройшли окремо. [Вивід](finding3-tests.log)
- `python3 -B -m unittest discover -s integration/e1_gate -p 'test_*.py'` — 50 PASS, 0 FAIL, 0 ERROR, 0 SKIP, exit 0. [Вивід](finding3-combined.log)

Запит рецензенту — повторно перевірити лише Finding 3. Звірити одноелементний контракт `exe_sha`, шість нових регресій і відмову на суперечливому фінальному знімку. Цільовий Е1 — NOT TESTED. Phase 1 — HOLD.
