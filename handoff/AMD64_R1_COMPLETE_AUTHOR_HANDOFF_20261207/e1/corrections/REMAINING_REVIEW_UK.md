# AMD64-R1 E1 · решта виправлень для повторного ревю

База `11e6f0127e62f63ac0c4ac1b3c2cccee94e756c7`. Політика допуску й production launcher збережені. Цільовий runtime не виконувався.

## Branch identity

Авторський документ, §2 рядок 33 і §3 рядок 46, задає `phase1-integration-merge` на погодженому точному HEAD та чисте дерево. Маніфест, рядки 10–14, відрізняє назву гілки й прив'язку commit. Синтетичний тест перевіряє, що лише `phase1-integration-merge` відповідає полю маніфесту зі списку випробуваних назв. Загальний guard окремо допускає `gazebo-sitl-integration`. Gate зчитує branch і перевіряє HEAD, але він не звіряє branch. [Документ](https://github.com/ok-ucu/gnss-denied-uav-navigation/blob/dac80b946d13be64b711ed9e537680a576e4c452/integration/e1_gate/AMD64_R1_DECISIONS_UK.md#L33) · [Маніфест](https://github.com/ok-ucu/gnss-denied-uav-navigation/blob/dac80b946d13be64b711ed9e537680a576e4c452/integration/e1_gate/AMD64_R1_MANIFEST.json#L10-L15) · [Загальний guard](https://github.com/ok-ucu/gnss-denied-uav-navigation/blob/dac80b946d13be64b711ed9e537680a576e4c452/integration/launch_phase1.py#L40-L42)

Єдине питання автору — чи має AMD64-R1 gate перед `--execute` вимагати точний збіг із `source.integration_branch` додатково до чинної прив'язки HEAD/manifest, чи назва гілки є операційною вимогою, яку верифікує власник допуску? [Поточна перевірка gate](https://github.com/ok-ucu/gnss-denied-uav-navigation/blob/11e6f0127e62f63ac0c4ac1b3c2cccee94e756c7/integration/e1_gate/run_e1_gate.py#L631-L640)

## Cleanup

Gate створює ексклюзивний Compose override з випадковим маркером лише для двох власних сервісів. Відновлення перевіряє маркер, project/service, ім'я, повний ID, Created, точний image ID, bind і restart policy. Підтверджені записи передаються чинному stop-by-ID, який повторно звіряє ідентичність і термінальний стан. Неповні, чужі або суперечливі записи не дають cleanup PASS. Загальний результат після втрати стартової відповіді лишається NOT TESTED навіть за підтвердженої зупинки. За наявності лише одного доведеного ресурсу зупиняється лише він. Сценарій передбачає довіру до Docker daemon, а маркер не є криптографічним засвідченням проти іншого адміністратора Docker.

Mock-сценарії покривають таймаути Compose/start та первинного inspect, відновлення двох ID, чужий запис, дубль ID та невідомий термінальний стан. Реальний fixture запустив лише два Ubuntu sleep-контейнери з network none. Стартова відповідь не використовувалася під час відновлення. Неправильний маркер відхилено. Обидва власні ID зупинено й перевірено. Exit процесів 137 зафіксовано, Docker stop повернув 0, residue після видалення власних fixture-контейнерів порожній. Це доказ припинення, а не graceful exit. Фактичний timeout daemon відтворено mock, не реальним fault injection.

## Перевірки

- Попередній набір — 39 PASS, 0 FAIL, 0 ERROR, 0 SKIP, exit 0. [Журнал](remaining-previous-39.log)
- П'ять доданих тестів, повний набір — 44 PASS, 0 FAIL, 0 ERROR, 0 SKIP, exit 0. Команда `python3 -B -m unittest discover -v -s integration/e1_gate -p 'test_*.py'`. [Журнал](remaining-combined.log)
- Реальний Docker fixture — exit 0. Команда `python3 -B evidence/amd64-r1-e1-corrections/remaining-docker-fixture.py`. [Код fixture](remaining-docker-fixture.py) · [Необроблений журнал gzip](remaining-docker.raw.log.gz)

Phase 1 — HOLD. Е1 — NOT TESTED до незалежного приймання й окремого допуску.
