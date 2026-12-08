# Сумісність і межі змін

Git fetch тільки в окремий клон підтвердив `origin/main=48856211a535a7a46e340b032a9aaf0d085a48bb`. Документація архіву вказує саме цю базу. Git підтвердив ancestry від `13867c4a2284def8a87dd1d71e250f99a7e1bff9` і трьох попередніх repair-комітів. Пряме накладання на 13867c4 пропускає залежності цієї лінії, зокрема `vio_latency_contract.py` і `vio_imu_preintegration.py`. На 4885621 Python/Bash syntax та production module imports пройшли. Відсутній `pymavlink` спричинив один однаковий skip у додаткових тестах. Після штатного ROS setup імпорт rclpy пройшов.

Архів накладено побайтово на новий detached worktree без адаптацій. Дані інвентарю порівнюють усі файли з обома Git-ревізіями. `SHA256SUMS` використовувався для перевірки пакета й не є зміною репозиторію. `COMPLETE_DIFF.patch` охоплює 22 шляхи, +927/−78. Diff check PASS.

| Шлях або група | Фактична зміна і наслідок |
|---|---|
| `isolated_imu.py` | First-fault latch, worker exitcode, last drain time; flush .010 → .003 с відносно 4885621, Outbox затримує fault до заявленого 1 с, IPC Queue лишається 32. Outbox додає окреме зберігання без незалежної числової межі. Два дефекти відтворено окремо. |
| `runtime_gc.py`, `run_vio_stream.py`, `run_pi5_vio.py` | collect/freeze і дуже високий threshold2 у двох runners. Це зміна політики пам’яті, а не інструментування. Офлайн-тест засвідчує значення threshold2 на CPython 3.12.3 і callback, але не producer latency, Pi 5 або гарантію відсутності full GC. |
| `vio_sensor_capture.py`, `vio_imu_preintegration.py`, `run_vio_stream.py` | Tuple-записи, metadata-only camera frames, абсолютні індекси rolling buffers. Юніт-тести підтримують еквівалентність у fixture та сигнал втрати непрочитаного IMU. Diagnostics інших rolling buffers можуть втрачати історичний префікс без overflow, отже довгі записи мають інший контракт доказів. |
| `vio_quality_gate.py`, виклик у `run_vio_stream.py` | Gyro derotation перед RANSAC. Синтетичні pitch/roll, translation і wrong-gyro тести пройшли. Це зміна поведінки frontend audit, потребує окремого ревю. |
| `vio_source_probe.py` | Критерій publication age використовує shared .157 с замість старих .180 с; readiness/coverage залежать від тривалості. Це зміна acceptance criteria, навіть із чинним порогом producer. |
| `run_vio_source_probe.sh`, `linux_gpu/run_source_runtime.py`, `stage_timing.py` | Duration 60–300 с, зміна бюджетів/місткості, atomic snapshot для deque export. Тести конфігурації пройшли; довгий runtime та повнота діагностики не перевірені. Witness source-equality реагує на незакомічений shell diff. |
| `SOURCE_FILES.txt` | Реєструє два нові Python-шляхи. |
| Вісім файлів `integration/tests/` | Тести GC, first fault/backlog, rolling windows, derotation, profiling, duration і порога age. Штатні тести архіву пройшли. |
| `TASKS.md`, `ЩО_ЗМІНЕНО.md` | Прочитано повністю. Твердження про historical cause та зовнішні runtime runs не підтверджені матеріалами цього ZIP. |

**Три попередні правки збережені:** Bash scope `set +u / source / set -u`, байтово незмінний `observe_frame_bridge.py` з idempotent shutdown і прямий ROS bridge у probe-owned режимі, physics `init=True`. Додаткові lifecycle fixtures пройшли. Живий integrated cleanup на цьому архівному overlay не перевірявся.
