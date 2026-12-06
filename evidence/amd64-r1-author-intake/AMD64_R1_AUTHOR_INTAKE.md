# AMD64-R1 · отримання авторського рішення

**Код отримано. Офлайн — 26 PASS, 0 FAIL, 0 ERROR, 0 SKIP. Цільова Е1 — NOT TESTED. Phase 1 — HOLD.**

На GitHub `claude/amd64-r1-e1-gate` вказує на `f720b8106284b445fc946ab4b077f8db96a408a2`, tree `f7101608ac80d170490f2b67e373925c7e38b36a`, автор Claude, батьківський commit `368e531cf6e18dc0d89eeb22aaf305154fcfe0d7`. Git merge-base із заявленим base дорівнює саме `368e531…`. Переносити всю історію цієї гілки на main немає підстав.

Віддалена `amd64-r1-e1-gate` містить той самий каталог побайтово в commit `dac80b946d13be64b711ed9e537680a576e4c452`, tree `c75eeaeec8d6a9307be50b3c60b25cf3e72b3b61`, Git-автор Олена Кулиняк. Єдиний parent — заявлена база `53af62d2ab18964b43306c181766287ddccef1ec`. Review-гілка використовує цю вже опубліковану ревізію. Окремий коміт додає лише матеріали intake. `git diff --exit-code f720b81 dac80b9 -- integration/e1_gate` та `cmp` із завантаженим авторським Markdown повернули 0. [Точний diff](author.diff) · [Blob-ідентичності](blob-identities.txt)

| Файл у integration/e1_gate | Фактичний вміст і доказ |
|---|---|
| AMD64_R1_DECISIONS_UK.md | Оригінальна документація, критерії Е1–Е5, рольовий допуск і окремий PR для Е3/Е4 |
| AMD64_R1_MANIFEST.json | Машинний профіль, поля перевіряє офлайн-набір. SHA-256 у [source-files.sha256](source-files.sha256) |
| E1_APPROVAL.template.json | Шаблон погодження. Тести покривають прив’язку, строк, бюджет і відмову до Docker без погодження |
| README.md | Штатна точка входу й процедура |
| run_e1_gate.py | Підготовка, перевірки, вісім критеріїв і звіт. Фактичний runtime — NOT TESTED |
| dataflash.py | Парсер і критерії свідка. Синтетичні логи перевіряють vision, arm, PARM, drops і пошкодження |
| test_e1_gate.py | 26 тестів зі штучними даними/mock, виконано на чистому `dac80b9` |

Успадковані V9/MAVROS зміни належать базовій історії. Diff від `53af62d` додає тільки каталог gate. Порівняння VIO та integration з V9 за правилом автора дало порожній diff. Це виконує перевірку однаковості коду Е2. Інженерне рішення про застосування Е2 до остаточного профілю залишається відкритим. Історичний V9 використовував camera.parm, а R1 задає externalnav.parm.

## Конфігурація

- Read-only звірка підтвердила всі три точні physics/FCU/transport image IDs та linux/amd64. Профіль обирає 9fd0c162… і вилучає 8195bb92…. Хост x86_64, NVIDIA Quadro T2000 Max-Q, драйвер 595.99.02, EGL vendor file читабельний, Docker 29.1.3 і Compose 2.40.3. Контейнерний Toolkit фактично запуском не перевіряли. [Сирий вивід](host.log)
- Firmware d8c8aa11…, overlay 0439624d…, два defaults 92b32a48… / 56faf306… і порядок параметрів звірено з історичним Е0. Overlay runtime на eeba418… підтверджено для синтетичного TIMESYNC. R1 live ELF, loaded overlay, applied params і persistence — NOT TESTED. Синтетична перевірка підтвердила точний generated externalnav hash 750208a4…. [Е0](https://github.com/ok-ucu/gnss-denied-uav-navigation/tree/e2db5cdcdf6acd6becbe033721fb93bffcc761dc/evidence/legacy-amd64-e0-20261206)
- VIO pin d33f6600… заявлено й перевірено статично відносно V9. Світ iris_runway та shadows=false задано, оригінальний patched_c_world.sdf є в дереві; SHA-256 у файлі ідентичностей. Ідентичність сформованого та живого світу — NOT TESTED.
- Оригінальний авторський журнал 26/26 окремо не знайдено. Власний прогін відтворив результат. [Команда](commands.txt) · [stderr unittest](test.stderr.log) · [stdout](test.stdout.log) · [exit](test.exit)

## Конкретні розбіжності для ревю

- Документ §2/3 задає `phase1-integration-merge`. `run_e1_gate.py:76–83,540–554` зчитує branch, а execute-перевірки прив’язують погодження до HEAD і manifest digest, без явного порівняння branch із полем маніфесту. Наявний Git ref не переміщували.
- Документ §6 вимагає незалежності від автора й оператора. `run_e1_gate.py:102–106` перевіряє заповненість і нерівність approver/reviewer. Незалежність від автора й оператора потребує окремого людського підтвердження.
- Документ §3 описує безперервний witness. `run_e1_gate.py:400–418` запускає окремі вікна й між ними читає TCP snapshots. TCP-команду викликає з `check=False`. Рев’ю має встановити, чи докази покривають проміжки і як відсутній TCP-доказ впливає на verdict.
- Документ §2 ідентифікує світ. `run_e1_gate.py:164,184` обчислює й записує його SHA-256. Маніфест містить назву й політику shadows без очікуваного SHA-256 згенерованого світу. Потрібно погодити зв’язування світу з точним HEAD і вхідним артефактом.
- Е3 та Е4 очікують окремого PR. Е5 має окремий допуск після Е4. Жоден цільовий прогін не виконано.
