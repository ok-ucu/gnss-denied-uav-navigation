# AMD64 · закриття Е0 і пакет незалежного ревю

**Непідписаний проєкт. Е0 прийнято в межах статичної перевірки. Phase 1 HOLD.** Вибір amd64 як напряму ревю зафіксовано. Затвердження інтеграційної конфігурації, приймальних критеріїв та runtime-допусків залишається відкритим. `runtime_admitted=false`, `execution_allowed=false`, `forwarding_enabled=false`.

## Встановлені статичні факти

- FCU images `sha256:9fd0c162fa51496d6456fb52001307e56030bf5ed325755a2797e5661435784a` і `sha256:8195bb92e1c8b997f046799ed862d154adb56e5733b2a2cdf859fe968dd987d0` мають різні IDs. Їхні перевірені `arducopter` побайтово однакові, SHA-256 `d8c8aa1126156c7c124fddb0dc0908704e0b9779a5b9fc5e40d24fa39b5f0d36`. Збіглися шляхи й SHA-256 усіх 62 файлів `default_params/*.parm`. Інші шари образів не порівнювали.
- V9 використовував `copter.parm → gazebo-iris.parm → camera.parm`. Проєкт інтеграції задає `copter.parm → gazebo-iris.parm → externalnav.parm`. Фактичний V9 `camera.parm` має SHA-256 `ea7b8412b15669e3aecc8a8609165d6a8d0e7b5d6d82aef11d12dce769efd5a5`. SHA-256 `750208a4362dcf9776e7c91a4b4888abbe3187586311b24d8f9c42e3ba305bac` належить офлайн-preview генерації `externalnav.parm`. Фактичне завантаження в інтеграційній сесії ще не перевірене. [Порівняння параметрів](route-parameters.diff)
- TIMESYNC 7/7 і очікуваний негативний результат прив'язані до source `53af62d2ab18964b43306c181766287ddccef1ec`, image `sha256:eeba41819880d63018915092d383c5fc6d0a327ec7d230ebe349669975685aaf` і overlay SHA-256 `0439624d0179d51e9f1996e9defafffd8790881d31057caf4ce2787450b77f83`. Це результат із synthetic peer у Docker network none. [Звіт suite](published-timesync-suite.json) · [Фінальний стан контейнера](published-timesync-container.txt) · [Опубліковані оригінали доказів](https://github.com/ok-ucu/gnss-denied-uav-navigation/tree/b410cdb8d62a9b330577ff3a407eb1cb9e316693/evidence/legacy-mavros-timesync-pass-20261206)

## Межі етапів

| Етап | Проєкт критерію для ревю | Стан |
|---|---|---|
| Е1 · Runtime-ідентичність | Зв'язати фактичний `/proc/<pid>/exe`, overlay з `/proc/<pid>/maps`, mount і завантажені параметри з погодженим маніфестом | NOT TESTED |
| Е2 · V9 source-only | Повторити чинні V9 критерії на обраній конфігурації. Незалежний локальний ROS-приймач, без vision ingress | NOT TESTED на проєктному маніфесті |
| Е3 · Clock-only | Незалежні same-session FCU brackets і applied anchors, flags (1,0), freshness та ≤20 мс envelope без екстраполяції. Явно зафіксувати межу усталеного режиму до запуску. Вибір штатного маршруту без vision ingress залишається відкритим | NOT TESTED |
| Е4 · Capture-only | Зібрати обидва wire-канали, перевірити freshness, timestamps, reset, permission deadline і нуль vision-пакетів до FCU. Власні read-only parameter queries і SYSTEM_TIME probe враховувати окремо від vision і MAVROS TIMESYNC | NOT TESTED |
| Е5 · Vision ingress / DISARMED fusion | Окремий допуск після Е4. `--simulation-disarmed-vision` дозволяє bounded vision ingress до SITL, тому не підходить для Е3 чи Е4 з нульовим vision egress | NOT TESTED |

Поточний source-age gate — **157 мс**. Історичні **180 мс** належать попередньому source-контракту. Межі **200 мс** transport freshness, **20 мс** mapping uncertainty і **500 мс** continuity вимірюють окремі величини. Для Е2–Е4 пропозиція щонайменше трьох прогонів плюс один довгий (≥200 с) залишається проєктом для незалежного ревю.

## Рішення для незалежного рецензента

1. Затвердити або повернути на доопрацювання конкретний amd64 комплект, включно з вибором `eeba418…` як кандидата transport. Історичний pinned образ і його admission залишаються окремими.
2. Затвердити склад маніфесту та точну інтеграційну ревізію, що відповідає чинному branch guard. `phase1-integration-merge` вказано як запропоновану гілку; merge не виконували.
3. Затвердити критерії Е2–Е4, кількість прогонів і окремий clock-only маршрут для Е3. Авторизацію запусків оформити окремо.

Відкриті поля маніфесту: незалежний рецензент і запис погодження, затверджений integration commit, runtime SHA-256 процесу FCU, attestation overlay mount і завантажених параметрів. Результати Е1–Е5 на проєктному маршруті позначено NOT TESTED. [Маніфест для ревю](AMD64_MANIFEST_DRAFT.json) · [Звіт Е0](E0_RESULTS.md)

Вихідний документ Claude та початкові артефакти Е0 збережено локально. `ORIGINALS.sha256` дозволяє звірити їх. Опубліковані копії перевірено на приватні погодження та секрети.
