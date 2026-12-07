# AMD64-R1 E1 · завершення виправлень і передача на приймання

**Технічні виправлення завершено в перевіреному офлайн та синтетичному обсязі. Незалежне повторне приймання очікується. Цільовий Е1 — NOT TESTED. Phase 1 — HOLD.**

| Артефакт | Git-ідентичність |
|---|---|
| Legacy base | `53af62d2ab18964b43306c181766287ddccef1ec` |
| Оригінал автора | [`f720b8106284b445fc946ab4b077f8db96a408a2`](https://github.com/ok-ucu/gnss-denied-uav-navigation/commit/f720b8106284b445fc946ab4b077f8db96a408a2) |
| Код автора на legacy base | [`dac80b946d13be64b711ed9e537680a576e4c452`](https://github.com/ok-ucu/gnss-denied-uav-navigation/tree/dac80b946d13be64b711ed9e537680a576e4c452/integration/e1_gate) |
| Intake | `f9e775dda0bee54c37e478ddc365838b2f0b414c` |
| Початкове незалежне ревю | [`1784f219f4edd8aa8b48178936077a2b59e1ec0c` · CHANGES REQUIRED](https://github.com/ok-ucu/gnss-denied-uav-navigation/blob/1784f219f4edd8aa8b48178936077a2b59e1ec0c/evidence/amd64-r1-e1-author-independent-review/REVIEW_UK.md) |
| Перший цикл виправлень | `11e6f0127e62f63ac0c4ac1b3c2cccee94e756c7` |
| Виправлена реалізація | [`2f4ba811d3011028f68e2a895d03fff5d128d03b`](https://github.com/ok-ucu/gnss-denied-uav-navigation/commit/2f4ba811d3011028f68e2a895d03fff5d128d03b) |
| Виправлене дерево | `3608484ca8345c403188185eb03198201aa21609` |

Початкові й виправлені байти машинного маніфесту збігаються. SHA-256 `1ffdd7097c56c6b78f6a0d136ce44ef008bd8bca22dfd3e0217243c6565b1719`. Ідентичності локальних об'єктів звірено з GitHub refs. Перший цикл виправлень входить до ancestry опублікованої fix-гілки. [Точний diff від коду автора](https://github.com/ok-ucu/gnss-denied-uav-navigation/compare/dac80b946d13be64b711ed9e537680a576e4c452...2f4ba811d3011028f68e2a895d03fff5d128d03b)

| Finding | Технічний статус і доказ | Межа висновку |
|---|---|---|
| Branch identity | **ВИМОГУ УТОЧНЕНО.** Власник допуску перевіряє `source.integration_branch` і фіксує in-scope SHA. Gate зберігає чинну прив'язку до HEAD/manifest. [Рішення A](E1_AUTHOR_DECISIONS.md#a--branch-identity) | Фактичну перевірку власником допуску не засвідчено. |
| Heartbeat/TCP | **FIXED у синтетиці.** Відсутній/частковий TCP snapshot не дає E1.7 PASS. Ненульовий exit із текстом PASS відхиляється. [Регресії](https://github.com/ok-ucu/gnss-denied-uav-navigation/blob/2f4ba811d3011028f68e2a895d03fff5d128d03b/evidence/amd64-r1-e1-corrections/after-review-regressions.log) | Дискретні спостереження не встановлюють безперервне покриття. |
| Final identity | **FIXED у синтетиці.** Змінений, відсутній або суперечливий digest у фінальному знімку не дає PASS. [Регресії](offline-44.log) | Зміни між знімками залишаються поза їхнім покриттям. |
| DataFlash | **FIXED у синтетиці.** Відсутній DSF дає NOT TESTED. Некоректний PARM фіксує помилку парсера, звіт створюється. [Регресії](offline-44.log) | Цільовий BIN і повноту runtime-доказу не перевірено. |
| Synthetic cleanup | **FIXED у перевіреному обсязі.** Втрачену відповідь відтворено у mock. На Docker fixture доведено відновлення власних ID, відхилення чужого маркера й підтвердження зупинки. Неповні або суперечливі докази не дають PASS. [Fixture і сирий журнал](https://github.com/ok-ucu/gnss-denied-uav-navigation/tree/2f4ba811d3011028f68e2a895d03fff5d128d03b/evidence/amd64-r1-e1-corrections) | Втрата відповіді реального daemon не інжектувалася. Fixture підтверджує термінальний стан із process exit 137. Цільовий cleanup — NOT TESTED. |

Авторський набір **26/26**, перші регресії **13/13**, завершальні **5/5**. Повторний запуск лише чинного набору з чистого точного source HEAD дав **44 PASS, 0 FAIL, 0 ERROR, 0 SKIP**, exit 0. Docker fixture повторно не запускався. Використано архівований доказ на виправленому коді, exit 0 і порожній residue після видалення власних fixture-контейнерів. [Свіжий сирий журнал](offline-44.log) · [Попередні сирі докази](https://github.com/ok-ucu/gnss-denied-uav-navigation/tree/2f4ba811d3011028f68e2a895d03fff5d128d03b/evidence/amd64-r1-e1-corrections)

Окремого повторного незалежного verdict для `2f4ba811d3011028f68e2a895d03fff5d128d03b` не знайдено в доступних refs і локальних матеріалах. GitHub API не повернув пов'язаних PR чи коментарів на цьому коміті. Початковий verdict стосується старої реалізації. Ця таблиця призначена для предметного приймання.

Історичний V9 збережено. Пряме успадкування Е2 **NOT ACCEPTED**, бо V9 використовував `camera.parm`, а AMD64-R1 — `externalnav.parm`. Поточний Е2 — **NOT TESTED**. Авторська позиція щодо Е1 допускає використання затвердженої процедури на точному SHA після чинних рішень. [Передані рішення автора](E1_AUTHOR_DECISIONS.md) · [Залишкові дії](E1_GROUP_MANAGER_FINAL_ACTIONS.md)
