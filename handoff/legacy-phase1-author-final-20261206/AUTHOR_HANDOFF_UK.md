# GNSS-denied UAV Navigation · передача автору · 2026-12-06

**Phase 1 — HOLD. Поточна інтеграційна валідація — BLOCKED.** Статичну перевірку Е0 та офлайн-валідацію EKF3 завершено. Для amd64-комплекту потрібні підтримувана цільова процедура, затверджені ідентичності й окремий допуск. Олена Кулиняк — Group Manager. Соломія Лещук — Linux operator.

## Підтверджені результати

- Gazebo + SITL і штатний cleanup пройшли у DISARMED source-only V9 без derotation на `4d12cbbdee58192d2fb886992c558ee764ca3cc1`. VIO — 62/62, незалежний ROS-приймач — 310/310. Докази охоплюють локальну доставку. [Результати V9](materials/v9/README.md)
- MAVROS 2.16.0 TIMESYNC — 7/7 позитивних випадків, `bad_domain` відхилено очікувано, максимальна абсолютна похибка 5 мс. Прогін використовував синтетичного loopback peer, точний образ `sha256:eeba41819880d63018915092d383c5fc6d0a327ec7d230ebe349669975685aaf` та source `53af62d2ab18964b43306c181766287ddccef1ec`. [Suite JSON](materials/timesync/final-replay/replay-final/suite.json)
- EKF3 — 217 офлайн PASS, один успішний цільовий повтор, один SKIP, декодовано 43 DataFlash BIN. Історичні журнали підтверджують aiding у задокументованих конфігураціях. Поточне ExternalNav fusion, точність навігації, політ і hardware-валідація залишаються NOT TESTED. Повторювати офлайн-оцінку EKF3 не потрібно. [Підсумок EKF3](materials/ekf3/EKF3_FINAL_VALIDATION.md)
- Пасивний інспектор — ACCEPTED у межах snapshot, 11/11 регресій і 6/6 незалежних перевірок. Виправлений синтетичний runner — ACCEPTED для власних синтетичних ресурсів, 11/11 регресій і позитивний та негативний Docker fixture. Первинний verdict CHANGES REQUIRED у попередній матриці стосується попередньої версії runner. [Індекс реалізацій і ревю](REPOSITORY_INDEX.md)

## Чому допуск актуального комплекту відкритий

Історичний pinned transport image відсутній. Ізольований PASS образу eeba418… покриває synthetic TIMESYNC. Для amd64-інтеграції потрібне окреме рішення про цей образ, firmware, точну integration branch/commit/tree і остаточний маніфест. FCU images 9fd0c162… та 8195bb92… мають різні ідентичності. Збіглися перевірений ELF arducopter і 62 default parameter files. Інші шари не порівнювали. Історичний V9 завантажував camera.parm. Запропонований маршрут містить externalnav.parm, перевірений на Е0 як офлайн-preview. [Порівняння параметрів](materials/e0/route-parameters.diff) · [Непідписаний маніфест](materials/e0/AMD64_MANIFEST_DRAFT.json)

Snapshot ідентифікує стан на момент знімка. Синтетичний runner підтверджує контроль і завершення власних тестових контейнерів. Цільова Е1-процедура має прив’язати живі процеси, бібліотеки, mounts, фактично застосовані параметри та персистентний стан до остаточного маніфесту. Вона також має підтвердити DISARMED, ізоляцію та нуль vision ingress до FCU протягом усього вікна запуску й штатний cleanup із кодами виходу. Погоджену штатну процедуру для цього обсягу на запропонованому комплекті не встановлено. [Документальне ревю Е1](materials/reviews/E1-document-review.md)

## Наявні штатні режими

- **Source-only DISARMED** запускає VIO з незалежним локальним ROS-приймачем. Історичний допуск і 62/62 належать точному профілю V9.
- **Ізольований TIMESYNC replay** використовує синтетичного peer. **Clock-only** на цільовому маршруті потребує окремого погодженого способу отримати незалежні native FCU brackets та applied anchors в одній сесії без vision ingress.
- **Capture-only** має задокументований контракт для двох каналів із нульовим vision egress до FCU. Чинний launcher відхиляє звичайний execute для непогодженого кандидата.
- **DISARMED vision ingress** дозволяє обмежене надходження vision до SITL у своєму окремому сценарії. Е1, clock-only Е3 та capture-only Е4 вимагають збереження їхньої нульової межі vision. Е5 розглядається окремо після Е4. [Рішення Е0](materials/e0/ENGINEERING_DECISION_UK.md)

[Рішення, потрібні від автора](AUTHOR_ACTION_REQUIRED.md) · [Матриця Е0–Е5](VALIDATION_MATRIX.md) · [Ревізії й докази](REPOSITORY_INDEX.md)
