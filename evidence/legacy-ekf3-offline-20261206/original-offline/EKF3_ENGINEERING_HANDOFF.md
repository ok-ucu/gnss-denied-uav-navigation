# EKF3 handoff · 2026-12-06

Phase 1 HOLD. Поточні source і TIMESYNC результати ізольовані. Поточний V9 BIN підтвердив активний EKF3 без ExternalNav ingress. Історичні BIN підтверджують ExternalNav aiding на інших сценаріях, а синтетичний covariance bench повторно проаналізовано за 1200 matched anchors. Поточне end-to-end fusion, acceptance і незалежна точність не перевірені.

Порядок незалежного ревю: (1) обрати транспортну ідентичність, звірити exact source/firmware/image/overlay provenance і native applied-clock, (2) узгодити вимірювальні домени й acceptance contract, (3) провести окремо допущений end-to-end capture-only gate без FCU egress, (4) після PASS і окремого допуску оцінити DISARMED fusion з synchronized GT та evidence estimator health, acceptance й dropout/recovery. Hardware і flight не включати в цей допуск.

Опубліковані докази: evidence/legacy-v9-runtime-pass-20261206 @ 08ed82ed1d2b825c66fc4cd2df8a4b2bef9149f8 та evidence/legacy-mavros-timesync-pass-20261206 @ b410cdb8d62a9b330577ff3a407eb1cb9e316693. Перевірена офлайн ревізія 53af62d2ab18964b43306c181766287ddccef1ec.

Див. EKF3_VALIDATION_STATUS.md, EKF3_OFFLINE_TEST_RESULTS.md, EKF3_EXISTING_FUSION_EVIDENCE.md і EKF3_REMAINING_BLOCKERS.md. Журнали, файли команд і результати аналізу додаються. Симулятор, FCU і фізичне обладнання не запускали. Production-код не змінювали.
