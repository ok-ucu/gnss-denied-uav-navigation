# Наступні рішення

1. Перевірити [звіт про worker fault](IMU_WORKER_FAILURE_REPORT.md) разом із `source/capture_meta.json`, IPC/IMU raw journals, `resources.json` і `SOURCE_RESULT.json` vioprobe4. Першопричина UNKNOWN.
2. Окремо погодити дизайн first-fault telemetry: монотонний час, producer/drain, typed exception, worker exit, sequence, put/get і стан drain thread. Ця телеметрія **ще не реалізована й не перевірена**. Спершу ізольовані fixture для overflow, exception та IPC failure. Якщо потрібен новий integrated run, оформити окреме погодження.
3. Зберегти всі admission і acceptance checks. Source-only startup і виправлені bootstrap/cleanup етапи не потребують повторного аудиту.
4. Тримати MAVROS окремо. Review точного amd64 transport ID, firmware, TIMESYNC, обох capture channels і final wire permission deadline. Апаратна інтеграція й FCU forwarding потребують окремого допуску.
5. Lateral fixes залишаються поза runtime ланцюжком. Перед рішенням потрібні primary fixK1–3 і окремі hardware/runtime докази.
