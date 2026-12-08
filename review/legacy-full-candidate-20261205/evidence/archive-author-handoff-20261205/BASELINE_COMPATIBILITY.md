# База та сумісність

Архівний `ЩО_ЗМІНЕНО.md` вказує `4885621`. Fetch в ізольованому клоні підтвердив точний commit **`48856211a535a7a46e340b032a9aaf0d085a48bb`**, який під час перевірки збігався з `origin/main`. Попередній runtime commit `13867c4a2284def8a87dd1d71e250f99a7e1bff9` є предком, але архівні snapshots залежать від наступних змін цієї гілки. [Попередній звіт](../archive-validation-20261205.AiD0pB/COMPATIBILITY_REPORT.md)

- `vio_latency_contract.py` відсутній на 13867c4 і не входить до архіву. Кандидатний `vio_source_probe.py` імпортує з нього `SOURCE_PUBLICATION_MAX_AGE_S`. Просте накладення архіву на 13867c4 не задовольняє цей імпорт.
- `vio_imu_preintegration.py` наявний в архіві, але є новим шляхом відносно 13867c4. Самостійне копіювання вибраних файлів без цього модуля також залишить незадоволені імпорти frame/idle preintegration. Архівний `run_pi5_vio.py` залежить від новішої лінії, де є `pi5_vio.py` та відповідний hardware contract.
- Для відтворення використовуйте чистий detached checkout `48856211a535a7a46e340b032a9aaf0d085a48bb`, окремий baseline checkout і накладення [COMPLETE_DIFF.patch](../archive-validation-20261205.AiD0pB/COMPLETE_DIFF.patch) лише в scratch. Залишайте `HEAD` на базі. Усі попередні контрольні суми та список файлів у [ARCHIVE_INVENTORY.md](../archive-validation-20261205.AiD0pB/ARCHIVE_INVENTORY.md).
- Накладення зберігає три попередні виправлення: вузький Bash nounset scope для ROS setup, idempotent ROS receiver shutdown із прямим probe-owned bridge та `init: true` у physics. Це підтверджено diff і наявними lifecycle fixtures. Інтегрований прогін архівного кандидата має статус NOT TESTED.

## Окремі зміни контрактів і поведінки

| Зміна | Значення для ревю |
|---|---|
| Publication age 180 → 157 мс | Analyzer бере жорсткіший поріг із `vio_latency_contract`. Це зміна acceptance contract. Критерії зі старих прогонів потрібно інтерпретувати на їхній ревізії. |
| Outbox і flush | Відносно 4885621 flush target змінено 10 → 3 мс. IPC-черга лишається на 32 batches, але з’являється додаткова producer-side deque з віковою політикою 1 с. Поведінка при saturation змінюється. Підтверджений дефект описано окремо. |
| Rolling windows та diagnostics | Зберігається останнє вікно. Eviction непрочитаного IMU має лічитися як loss. Старі записи інших потоків можуть зникнути з експорту через штатне eviction. Окремо змінено місткість профілювання і witness залежно від duration, camera buffer тримає метадані. |
| Derotation | Змінено вхід до RANSAC та поведінку spatial audit. Синтетичні unit fixtures пройшли. Історичне усунення spatial-coverage збою лишається UNVERIFIED. |
| Raspberry Pi GC policy | `gc.collect()`, `gc.freeze()` і великий threshold2 тепер викликаються також у Pi runner. CPython 3.12.3 unit-тести підтверджують wiring і значення порога. Поведінку Pi, довготривале RSS і latency не перевіряли. |
| Duration і profiler | Probe підтримує 60–300 с, а readiness/coverage, timeout і бюджети evidence залежать від тривалості. Profiler бере snapshot deque для запису. Довгі інтегровані прогони потребують незалежної перевірки. |
