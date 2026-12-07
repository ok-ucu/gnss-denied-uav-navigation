# Актуальні блокери AMD64-R1

## 1. Цільовий Е1 · NOT TESTED

Gate на `fb952666de119f9c3a81f1ccecea5ac0a1b64ec0` (tree `4f19dd66a6083b5ab02660823c993bb904a399b4`) технічно **ACCEPTED**. П'ять findings **CLOSED**, 50 офлайн-тестів пройшли без FAIL, ERROR чи SKIP. Синтетичні сценарії перевірили відмову за неповних heartbeat/TCP, live identity і DataFlash-доказів та cleanup власних ресурсів. [Приймання](e1/reviews/final.md) · [Матеріали виправлень](e1/corrections/)

У доступному пакеті відсутні підтверджене людське погодження на точний source/manifest, окремий runtime-допуск і цільовий `E1_RESULT.json` із PASS. Власник допуску перевіряє branch identity за авторським рішенням, фіксує in-scope SHA і SHA-256 маніфесту, межі, строк та бюджет. Лише цільовий прогін може підтвердити живі ідентичності, фактично застосовані параметри, DISARMED, ізоляцію та cleanup у заявленому профілі. [Дії власника допуску](e1/closure/E1_GROUP_MANAGER_FINAL_ACTIONS.md)

## 2. Штатна процедура R1 Е2 · BLOCKED

Історичний V9 `20261206-v9disarmed1` підтвердив **62/62** і доставку **310/310**. Офлайн-перерахунок усіх 62 критеріїв з первинних матеріалів відтворив збережений результат. Окремий валідатор пройшов **22/22** після виправлень ділення на нуль та суперечливих phase markers. [Матриця](e2/validation/E2_VALIDATION_MATRIX.csv) · [Сирі журнали валідатора](e2/offline_validator/) · [SOURCE_RESULT.json](e2/raw_logs/V9/run/evidence/source-probe/SOURCE_RESULT.json)

`integration/linux_gpu/run_source_runtime.py:372` вибирає `camera.compose.yaml`. Рядок 33 задає `copter.parm → gazebo-iris.parm → camera.parm`. `integration/e1_gate/AMD64_R1_MANIFEST.json:47` вимагає `externalnav.parm` як третій defaults-файл. У R1 overlay додано 16 ключів, вилучено один, спільні значення збігаються. Вплив різниці на цільові таймінги, worker та доставку лишається UNPROVEN. [Фактичний diff і SHA-256 профілів](e2/parameter_comparison/E2_PARAMETER_PROFILE_DIFF.md) · [Точка входу](https://github.com/ok-ucu/gnss-denied-uav-navigation/blob/fb952666de119f9c3a81f1ccecea5ac0a1b64ec0/integration/linux_gpu/run_source_runtime.py#L372) · [Compose](https://github.com/ok-ucu/gnss-denied-uav-navigation/blob/fb952666de119f9c3a81f1ccecea5ac0a1b64ec0/integration/linux_gpu/camera.compose.yaml#L33) · [Маніфест](author_documents/AMD64_R1_MANIFEST.json)

Автор відхилив пряме успадкування V9. У перевірених ревізіях відсутня погоджена штатна source-only процедура для заявленого R1. Новий прогін історичного launcher застосував би `camera.parm`; повторний офлайн-розбір працював би з тим самим історичним доказом. Для актуального Е2 потрібні цільовий Е1 PASS, рішення щодо точної процедури R1 та докази фактично застосованого профілю і виконання 62 критеріїв з незалежним ROS-приймачем без передачі vision до FCU. [Рішення автора](author_documents/E1_AUTHOR_DECISIONS.md)
