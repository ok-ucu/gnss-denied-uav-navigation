# Відомі проблеми

- **Відкрито.** vioprobe4 провалив `worker_health`, `no_recovery_or_imu_gap`, `publication_availability` і `subscriber_availability`. Початкова причина `worker_fault` **UNKNOWN**. [Хронологія](IMU_WORKER_FAILURE_REPORT.md)
- **Закрито за перевіреним scope.** Bash/ROS Jazzy bootstrap, сигнал і shutdown ROS receiver, reaping у physics container. Штатні acceptance checks залишилися чинними.
- **Окремий контур.** Для MAVROS є два локальні amd64 кандидати 2.16.0 з відповідним TIMESYNC overlay. Жоден не відповідає історичному pinned transport ID. Native clock і permission deadline залишаються предметами transport review. [MAVROS evidence](evidence/legacy-simulation-blockers-20261204/MAVROS_IMAGE_STATUS.md)
- **UNVERIFIED.** Legacy lateral fixes залишаються на ревю. Історичні fixK1–3, 110–118 мс publication gaps, нуль audit rejects і усунення spatial coverage defect потребують первинних записів.
