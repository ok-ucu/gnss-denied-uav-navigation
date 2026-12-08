# Відмови й відтворені дефекти

1. **Штатний FAIL:** `test_shell_dispatch_precedes_prerequisites_and_preserves_legacy_body`. Baseline PASS, candidate FAIL. Перевірка порівнює working-tree shell body з Git HEAD. Архів змінює duration у цьому блоці, тому незакомічений overlay відхиляється коректно. Тест і HEAD не змінювалися для отримання PASS.
2. **Outbox приймає прострочений пакет:** `integration/isolated_imu.py:104`. Put у звільнену IPC-чергу відбувається до перевірки віку. Якщо весь backlog вдалося віддати, функція повертає True, оминаючи перевірку дедлайну. Відтворено: пакет створено у t=100, місце звільнено, send у t=102 доставляє його за MAX_BACKLOG_S=1, first_fault=None. Штатний expiry fixture тримає queue full і цей випадок пропускає.
3. **First-fault export може заблокуватися:** `integration/isolated_imu.py:67`. Worker subprocess завершується з exit 17, утримуючи lock shared source. `set()` установлює fault event після bounded lock attempt, але `first()` читає synchronized value без дедлайну. Ізольований parent вивів `event_set True` і не повернувся з `first()` до двосекундного зовнішнього timeout. Аналогічний ризик у читанні synchronized backlog values потребує окремого ревю. Штатний тест abandoned lock перевіряє set, а не export.

[Відтворювані мікротести](edge-cases.py) · [Сирий вивід на CPython 3.12.3](candidate-extra.log) · [Штатний traceback](candidate.log).
