# DISARMED VIO source validation · 2026-12-05

**SOURCE_RESULT.json: FAIL. Parent startup and container cleanup: PASS. Launcher exit 1. Phase 1 HOLD.**

Виконано один погоджений OFF/ON/OFF прогін `20261205-vioprobe2` на кандидаті `b71c118638385897b6de88468fb91afe76b918dd` в окремому чистому локальному клоні на гілці `gazebo-sitl-integration`. Обидва погоджені image ID звірено перед стартом. Наявні гілки не перезаписувалися. Підставу та межі перевірки погодження зафіксовано в `authorization.txt`.

Попередній збій ROS Jazzy bootstrap не повторився. Зафіксовано всі чотири межі OFF/ON/OFF, файл `SOURCE_RESULT.json` та фактичні повідомлення незалежного локального ROS-приймача.

| Метрика | Результат |
|---|---:|
| Capture | 60.095 с |
| Перша публікація після старту capture | 2.288 с |
| Кадри source | 300 |
| Публікації / незалежно отримано | 287 / 287 |
| Порядок та ідентичність stamps | PASS |
| Частота публікації за wall clock | 4.948 Гц |
| Максимальна прогалина публікацій, включно з хвостом | 354.541 мс |
| Максимальна прогалина незалежного приймання, включно з хвостом | 354.534 мс |
| Publication → subscriber p95 | 1.054 мс |

Єдина невдала перевірка штатного `SOURCE_RESULT.json` — `collection_exits_and_cleanup`. Після OFF/ON/OFF скрипт повідомив, що для PGID 532 знадобився force shutdown і завершення групи не вдалося підтвердити. Це спостереження не визначає, чи процес групи залишався активним, чи зберігався запис про вже завершений процес. Незалежний ROS-приймач (PID 530) повернув 1. Його stderr містить `RCLError: failed to initialize wait set: the given context is not valid`, потім `RCLError: failed to shutdown: rcl_shutdown already called on the given context`. `collection.exit=1`. Штатний verdict збережено без змін.

Probe прибрав власну візуальну сцену та підтвердив DISARMED після проби: 4 heartbeat, BAD_DATA=0. Батьківський launcher підтвердив повну зупинку обох контейнерів у `source-owned-final.json`. Додатковий terminal capture за їхніми immutable IDs зберігає stdout та stderr включно із завершенням. Внутрішній cleanup probe і зовнішній cleanup контейнерів мають окремі результати.

MAVROS чи FCU forwarding не запускалися. Другого прогону і правок не було.
