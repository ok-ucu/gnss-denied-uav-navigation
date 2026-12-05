# Legacy Phase 1 · технічна передача 2026-12-05

**Source-only startup COMPLETE. Phase 1 HOLD.** Останній інтегрований кандидат `13867c4a2284def8a87dd1d71e250f99a7e1bff9`. `vioprobe4` має 58/62 PASS. Внутрішній і контейнерний cleanup пройшли. Початковий тригер IMU worker fault залишається UNKNOWN.

- [Поточний стан](CURRENT_PROJECT_STATUS.md) і [відомі проблеми](KNOWN_ISSUES.md)
- [Git-ідентичності](COMMIT_HISTORY.md) і [хронологія прогонів](RUNTIME_RUN_HISTORY.md)
- [Звіт про IMU worker](IMU_WORKER_FAILURE_REPORT.md) і [невідомі](UNRESOLVED_QUESTIONS.md)
- [Маніфест доказів](EVIDENCE_MANIFEST.md) і [передача на ревю](REVIEW_HANDOFF.md)

Перевірити копії можна командою `sha256sum -c SHA256SUMS` з цієї теки. Для повторного офлайн-витягу часової шкали використайте Python-команду нижче. Вона підставляє шлях до опублікованих копій у раніше виконаний скрипт. Симулятор не потрібен.

```sh
python3 -B - <<'PY'
from pathlib import Path
base = Path.cwd()
p = base / 'evidence/legacy-vio-worker-fault-analysis-20261205/analyze.py'
text = p.read_text().replace("root=Path('<OPERATOR_HOME>/visual')", "root=Path.cwd()/'evidence'", 1)
exec(compile(text, str(p), 'exec'))
PY
```
