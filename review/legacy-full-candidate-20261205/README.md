# Legacy full archive review · 2026-12-05

**UNACCEPTED REVIEW CANDIDATE**
**OFFLINE VALIDATION FAIL**
**NOT APPROVED FOR INTEGRATED RUNTIME**
**Phase 1 — HOLD**

База `48856211a535a7a46e340b032a9aaf0d085a48bb`. Перший review-коміт зберігає всі 20 файлів коду й тестів, обидва авторські описи та маніфест. Усі 22 author hashes збігаються. Оригінальний ZIP додано побайтово. Накладення не містить самостійних виправлень до архівного коду. Точний порівняльний diff і результати описані в [попередній валідації](evidence/archive-validation-20261205.AiD0pB/FINAL_VALIDATION_REPORT.md).

Попередні три ремонти успадковано через Git ancestry і звірено в архівному накладенні: ROS Jazzy bootstrap `b71c118638385897b6de88468fb91afe76b918dd`, shutdown спостерігача й прямий міст `13906d34b42b6581a860918b19fb94d7f30ae4fc`, Docker init і reaping `13867c4a2284def8a87dd1d71e250f99a7e1bff9`. Окремі cherry-pick не потрібні.

| Офлайн-прогін на CPython 3.12.3 | PASS | FAIL | SKIP |
|---|---:|---:|---:|
| Чистий baseline | 225 | 0 | 1 |
| Незакомічене накладення кандидата | 257 | 1 | 1 |

Тодішній witness FAIL зафіксував різницю між незакоміченим shell overlay і Git HEAD. Результат збережено як фактичний. Після review commit тести не повторювалися. Два відтворені поведінкові дефекти незалежні від witness:

1. Outbox доставляє пакет віком 2 с за ліміту 1 с, якщо IPC-слот звільнився перед повторним `send()`.
2. First-fault export блокується після завершення власника shared lock. Перевірка `first()` перевищила зовнішній timeout 2 с.

В [описі дефектів](evidence/archive-author-handoff-20261205/CONFIRMED_DEFECTS.md) наведено вихідні журнали, команди й прогалини в регресіях. Зміни acceptance age 180 → 157 мс, Outbox, rolling diagnostics, derotation і Pi GC policy винесені в [окремий розбір](evidence/archive-author-handoff-20261205/BASELINE_COMPATIBILITY.md).

Історичний vioprobe4 на `13867c4…`: 58/62, cleanup PASS, 240/240, прогалина ~6,816 с. Перший тригер `worker_fault` **UNKNOWN**. Заявлені зовнішні стендові PASS та історичний причинний ланцюг GC → GIL stall → queue.Full залишаються [UNVERIFIED](evidence/archive-author-handoff-20261205/UNVERIFIED_CLAIMS.md).

Gazebo GUI автономної сцени відкрився, модель зареєстрована світом і обидва процеси завершилися штатно. Знімка моделі немає. Ізольований спільний GUI+SITL запуск та SITL telemetry залишилися BLOCKED через відсутність погодженої конфігурації і scope. [GUI-журнали](evidence/legacy-gazebo-gui-demo-20261205.LGDers/DEMO_STATUS.md)

[Маніфест](EVIDENCE_MANIFEST.md) · [Список усіх змінених файлів](FILES.txt) · [Винятки публікації](PUBLICATION_EXCLUSIONS.md) · [Раніше опублікований handoff](https://github.com/ok-ucu/gnss-denied-uav-navigation/tree/handoff/legacy-phase1-20261205)
