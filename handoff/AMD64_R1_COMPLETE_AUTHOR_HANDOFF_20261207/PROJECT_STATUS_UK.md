# Стан проєкту

| Предмет | Статус | Межа доказу |
|---|---|---|
| Е0 static validation | PASS | Статичні ідентичності. |
| Е1 gate | ACCEPTED | Технічний verdict на `fb95266`. |
| Е1 offline | 50/50 PASS | 0 FAIL, ERROR, SKIP. |
| Е1 findings | 5/5 CLOSED | Фінальне технічне ревю. |
| Е1 target runtime | NOT TESTED | Потрібні окреме людське приймання, допуск і результат. |
| Е2 historical V9 | 62/62 HISTORICAL PASS | Конфігурація camera.parm, RX 310/310. |
| Е2 offline validator | 22/22 PASS | Синтетичні та офлайн перевірки. |
| Е2 configuration equivalence | UNPROVEN | R1 задає externalnav.parm. |
| Е2 current AMD64-R1 | BLOCKED | Усім 62 цільовим критеріям бракує runtime-доказу. |
| Е3 historical TIMESYNC | 7/7 PASS | Синтетичний loopback. |
| Е3 current AMD64-R1 | NOT TESTED | Native same-session clock-only evidence відсутній. |
| Е4 current AMD64-R1 | NOT TESTED | Capture-only та цілісність обох каналів не верифіковані. |
| Е5 historical offline evidence | ЗБЕРЕЖЕНО | EKF3 217 PASS, один успішний цільовий повтор, один SKIP, 43 BIN. |
| Е5 current AMD64-R1 | NOT TESTED | Фактичний fusion потребує окремого допуску та доказів. |
| Phase 1 | HOLD | Цільові інтеграційні передумови відкриті. |
