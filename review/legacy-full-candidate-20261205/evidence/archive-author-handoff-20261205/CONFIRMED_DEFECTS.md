# Підтверджені дефекти архівного кандидата

Baseline `48856211a535a7a46e340b032a9aaf0d085a48bb`. Накладення архіву ізольоване й незакомічене. Посилання на рядки нижче стосуються накладеного архіву. Точні байти змін є в [COMPLETE_DIFF.patch](../archive-validation-20261205.AiD0pB/COMPLETE_DIFF.patch).

## 1. Outbox віддає прострочений IPC-пакет

`integration/isolated_imu.py:104–123`. `Outbox.send()` спочатку робить `put_nowait(self.waiting[0])` (109) і вилучає успішно доставлені пакети (112). Якщо черга очікування спорожніла, метод повертає `True` на 115–116, тож перевірка віку на 117–123 не виконується. Це також дозволяє передати прострочені пакети з початку черги до перевірки віку пакетів, які після цього залишилися.

Відтворення зі штатним `MAX_BACKLOG_S=1.0`: тестова IPC-черга на один слот спочатку зайнята. Пакет `sequence=0` створено в `t=100` і залишено в Outbox. Слот звільняється перед викликом `send(now=102)`. Фактичний результат **`True`, `first_fault=None`, пакет доставлено** після 2 с. Це поведінковий дефект заявленого дедлайну, незалежний від розміру тестової черги.

`test_outbox_expiry_is_a_first_fault_never_a_silent_drop` (`integration/tests/test_isolated_imu.py:168–178`) залишає IPC-заповненою до перевірки після дедлайну. `test_spawned_worker_faults_when_stall_exceeds_backlog_age` також тримає споживача заблокованим. Жоден не перевіряє звільнення слота після expiry, але до наступного виклику `send()`. Потрібний окремий fixture для цього переходу.

## 2. Експорт first-fault може зависнути

`integration/isolated_imu.py:45–57` обмежує захоплення `source` lock у `set()` до 0,1 с і встановлює event навіть після таймауту. Водночас `FaultLatch.first()` на 67–71 читає `self.source.value` через синхронізований shared array, який повторно захоплює той самий lock без дедлайну. Production шлях експорту проходить через `IsolatedImuReceiver.diagnostics():304–308` і `vio_sensor_capture.py:401`. Читання backlog використовує інші синхронізовані значення. Їхнє блокування окремо не відтворювали.

У fixture Linux child захоплює shared lock і завершується через `os._exit(17)` без release. Parent збирає child, звіряє exit 17, викликає `set()` і виводить `event_set True`. Після виклику `first()` окремий тестовий subprocess не повертається до **зовнішнього timeout 2 с**. Тестовий контролер зупиняє його. Зібрати статус child вдалося. Відмова залишилася в читанні залишеного lock.

`test_fault_latch_never_hangs_on_an_abandoned_lock` (`integration/tests/test_isolated_imu.py:237–251`) справді викликає `first()`. Проте він обмежує час тільки для `set()`. Власник lock у цьому тесті — живий thread, який відпускає lock після `release.wait(5)`, тому навіть блокувальний `first()` зрештою проходить. Потрібен fixture з завершеним власником, окремим зовнішнім дедлайном і перевіркою повного `diagnostics()` export.

## Відтворення й середовище

Точний існуючий [edge-cases.py](../archive-validation-20261205.AiD0pB/edge-cases.py), [команди Docker та імпортів](../archive-validation-20261205.AiD0pB/run-extra.sh), [сирий журнал](../archive-validation-20261205.AiD0pB/candidate-extra.log) і [журнал штатних тестів](../archive-validation-20261205.AiD0pB/candidate.log). У первинному прогоні `run-extra.sh` запускав із candidate worktree `python3 -B ../edge-cases.py` після копіювання fixture в батьківський scratch-каталог. Окрема команда для відтворення лише цих двох випадків у тому самому вже підготовленому scratch:

```sh
e=<OPERATOR_HOME>/visual/archive-validation-20261205.AiD0pB
scratch=$(cat "$e/scratch-path.txt")
cp "$e/edge-cases.py" "$scratch/edge-cases.py"
docker run --rm --pull=never --network none --read-only --cap-drop ALL \
  --tmpfs /run/test-tmp:rw,exec,mode=1777 \
  --mount "type=bind,src=$scratch,dst=$scratch,readonly" \
  --workdir "$scratch/candidate" \
  -e "PYTHONPATH=$scratch/candidate/integration:$scratch/candidate/integration/tests:$scratch/candidate/vio" \
  -e TMPDIR=/run/test-tmp -e HOME=/run/test-tmp --entrypoint /bin/bash \
  sha256:1653eb3241db282628fab9a528328aede57d556c0f16bdaa3e0d7ef3c49faed9 \
  -c 'set -e; source /opt/ros/jazzy/setup.bash; python3 -B ../edge-cases.py'
```

Linux amd64, CPython 3.12.3, ROS Jazzy, NumPy 1.26.4, OpenCV 4.6.0. Якщо scratch недоступний, відновіть окреме незакомічене накладення на точній базі за [інструкцією сумісності](BASELINE_COMPATIBILITY.md). Exit 0 fixture засвідчує відтворення двох дефектів.
