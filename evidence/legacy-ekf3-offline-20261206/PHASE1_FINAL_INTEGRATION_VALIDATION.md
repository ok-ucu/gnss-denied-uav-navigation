# Phase 1 · консолідована інтеграційна валідація

**Підсумковий вердикт — BLOCKED (Phase 1 HOLD).** Е0 пройдено. Компонентні докази VIO, MAVROS та EKF3 зберігають чинність у межах своїх конфігурацій. Для запропонованого amd64-комплекту відсутні інтеграційні докази Е1–Е5. Перевірений source review `53af62d2ab18964b43306c181766287ddccef1ec`, tree `a85f34b895d3fd2968d2bae0a87ffa97f2bfc53c`. Проєктний інтеграційний commit ще не затверджено. Group Manager — Олена Кулиняк. Linux operator — Соломія Лещук. [Маніфест і статичні докази Е0](https://github.com/ok-ucu/gnss-denied-uav-navigation/tree/e2db5cdcdf6acd6becbe033721fb93bffcc761dc/evidence/legacy-amd64-e0-20261206)

## Матриця Е0–Е5

| Етап | Покрито наявними доказами | Статус запропонованого комплекту | Чинна процедура й межа її застосовності |
|---|---|---|---|
| **Е0 · Статичні ідентичності** | Source/tree, VIO pin, образи, firmware, overlay та параметри звірено. FCU images різні, перевірені ELF і 62 default parameter files однакові. Фактичний V9 camera.parm і проєктний externalnav.parm мають різні SHA-256. | **PASS** у статичному обсязі. | Статична перевірка завершена. Не переносить ідентичності файлів на живі процеси. |
| **Е1 · Runtime-ідентичності та ізоляція** | Snapshot прийнято. Source-only V9 і loopback TIMESYNC мають журнали startup/cleanup своїх конфігурацій. Синтетичний runner має 7/7 PASS і незалежний verdict CHANGES REQUIRED. | **BLOCKED**. Атестація живих ELF/overlay/mounts, застосовані параметри, DISARMED, повночасова ізоляція й cleanup на точному комплекті **NOT TESTED**. | Є окремі дозволені в минулому source-only та loopback процедури. Чинної погодженої Е1-only процедури для цього комплекту не встановлено. |
| **Е2 · Відтворюваність VIO** | V9 `4d12cbb…`, FCU image `9fd0c162…` і camera.parm: 62/62 PASS, локальний ROS-приймач 310/310. | **NOT TESTED** на проєктному FCU image `8195bb92…` і точному source-only профілі. | Штатний source-only launcher існує. Попередній допуск і доказ обмежені історичними ідентичностями. Новий прогін виправданий лише за необхідності закрити різницю профілю й image. |
| **Е3 · Синхронізація часу** | TIMESYNC 7/7 PASS, negative bad_domain expected rejection, макс. offset 5 мс на точному `eeba418…`, synthetic peer з network none. V9 applied trace містить упорядковані записи, спільні ROS labels і parser/pacing flags. | **NOT TESTED** для native same-session mapping на запропонованій конфігурації. | Ізольований replay уже виконано. Для native clock потрібен погоджений clock-only маршрут без vision ingress, а також незалежні FCU brackets і applied anchors. |
| **Е4 · Передача та цілісність** | V9 перевірив локальну ROS-доставку. Replay перевірив loopback wire і reset у своїй схемі. Синтетичні тести перевірили відмови, дедлайни та нуль vision egress як політику. | **BLOCKED**. Обидва end-to-end wire-канали, своєчасність і нуль FCU vision egress **NOT TESTED** на точному комплекті. | Capture-only контракт задокументовано. Для непогодженого amd64-кандидата чинний launcher відхиляє звичайний execute. Vision ingress режим не підходить. |
| **Е5 · Інтеграційні докази EKF3** | Офлайн-оцінку завершено. Історичні BIN і synthetic bench засвідчують ExternalNav aiding та реакції на covariance/dropout. У V9 EKF3 активний із GPS, VISP/VISV 0/0. | **NOT TESTED**. Поточне estimator acceptance, fusion і точність не встановлено. | Документований DISARMED ingress існує для окремого погодженого сценарію. Потрібні Е4 PASS та окреме рішення для цього точного комплекту. |

## Статус компонентів

| Компонент | Статус і межа |
|---|---|
| Gazebo + SITL | **PASS** у наявному DISARMED V9 source-only прогоні. Спільна робота запропонованого комплекту за Е1 — **NOT TESTED**. |
| VIO та незалежний ROS receiver | **PASS** 62/62 та 310/310 на історичному V9. |
| MAVROS / TIMESYNC | **PASS** 7/7 у synthetic loopback. Native FCU clock та end-to-end транспорт на точному маршруті — **NOT TESTED**. |
| EKF3 | **PASS** у завершеному офлайн-обсязі: 217 штатних PASS, один успішний цільовий повтор, один SKIP, 43 BIN. Історичне aiding підтверджено у визначених сценаріях. Поточний інтеграційний fusion — **NOT TESTED**. [Консолідована оцінка EKF3](EKF3_FINAL_VALIDATION.md) |
| Пасивний інспектор | **PASS** для snapshot. Реалізація `f1ec428584ce0f045b946d19f9acf2445f5998b6`, 11/11 регресій, 6/6 повторного ревю. Результат не покриває весь інтервал роботи. [Прийняте ревю](https://github.com/ok-ucu/gnss-denied-uav-navigation/tree/fa7bcf9d2affb31442722dbf619315c32b509fe7/evidence/legacy-e1-passive-identity-rereview-20261206) |
| Синтетичний runner | **PASS** 7/7 та synthetic fixture. **FAIL за незалежним прийманням реалізації (CHANGES REQUIRED)**. Це окремо від результату тестів. [Ревю runner](https://github.com/ok-ucu/gnss-denied-uav-navigation/tree/05339f9c983e9cb74b954694fdcab3a0cf20a6b4/evidence/legacy-e1-isolated-runner-review-20261206) |

## Єдиний перелік для відповідального інженера

**Технічні вимоги**

1. Визначити штатну контрольовану процедуру Е1 без vision ingress. Якщо використовується runner `568ee1a19de83af2d7c99a7357bdcdcf708f5882`, закрити три підтверджені дефекти ревю: передстартову перевірку ефективної Docker-конфігурації, перевірку повноти snapshot і несуперечливий фінальний стан cleanup. Використати прийнятий інспектор та чинне завдання `E1_ISOLATED_RUNTIME_IDENTITY_TASK.md`.
2. На точному маршруті зібрати runtime-ідентичності, застосовані параметри й персистентний стан, DISARMED heartbeat, bounded cleanup і незалежний доказ нуля vision за весь можливий інтервал на FCU endpoint. Для Е3 потрібні ≥3 applied anchors, ≥10 незалежних FCU brackets, freshness ≤200 мс і envelope ≤20 мс без екстраполяції. Синтетичні 5 мс цього не забезпечують.
3. Для Е4 довести цілісність обох каналів, часові мітки, дедлайни, original permission на останній межі та відсутність stale/invalid/duplicate і vision egress. У прийманні розділити поточні 157 мс source age, 200 мс transport freshness і 500 мс continuity. Історичні 180 мс залишити в контексті історичного source. Для Е5 після Е4 потрібні явний ExternalNav aiding, докази estimator acceptance/innovations, dropout/reset/recovery і незалежний синхронізований GT.

**Вимоги допуску**

- Відповідальний за безпеку погоджує точні integration branch/commit/tree у межах чинного guard, SHA-256 остаточного amd64-маніфесту та immutable image/firmware/overlay/parameter identities. Історичний pinned transport ID відсутній. Образ із PASS isolated replay потребує окремого допуску для інтеграційного маршруту.
- Одне консолідоване рішення має визначити допустимі межі Е1–Е4, критерії та докази переходу. Е5 потребує окремого DISARMED допуску після Е4. Наявні `runtime_admitted=false`, `execution_allowed=false` та `forwarding_enabled=false` зберігаються.

## Спільні докази та перевірки, які не потрібно повторювати

- Е0 повторно використовується як очікувані ідентичності для Е1. Сесійний звіт Е1 можна повторно використати в інших етапах лише за збігу точного комплекту, профілю, scope й, де потрібно, тієї самої сесії.
- Е2 і Е4 мають спільні source timestamps і gap metrics. Один повний синхронний trace може покрити обидва набори критеріїв у межах погодженої конфігурації. Native clock witness Е3 і capture-only Е4 можуть бути зібрані в одній допустимій сесії, якщо окремо оцінено повноту обох доказів. Е5 vision ingress відокремлюється від zero-egress Е4.
- Не повторювати завершені Е0, Gazebo/SITL, V9 62/62, ROS 310/310, isolated TIMESYNC 7/7, 217 офлайн PASS та цільовий повтор, декодування 43 BIN, регресії та незалежне ревю інспектора, synthetic runner 7/7 без конкретної нової розбіжності. Новий замір потрібен лише для відкритого критерію або іншої точно визначеної конфігурації.

Звіт консолідує наявні докази. Нових тестів чи runtime не виконували.
