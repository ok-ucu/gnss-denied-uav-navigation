# Матриця Е0–Е5

| Етап | Прямий доказ і його конфігурація | Актуальний amd64-комплект | Що закриває критерій |
|---|---|---|---|
| Е0 | Статична звірка source/tree, образів, ELF, overlay, preview параметрів. [Звіт](materials/e0/E0_RESULTS.md) | **PASS** у статичному обсязі | Використати зафіксовані значення як очікувані ідентичності |
| Е1 | V9 startup/cleanup та DISARMED у source-only. Інспектор і runner прийнято в межах snapshot і синтетики. [Ревю](REPOSITORY_INDEX.md) | **BLOCKED**. Runtime-ідентичності і безперервна ізоляція цільового профілю **NOT TESTED** | Погоджена no-vision процедура, живі ідентичності, параметри, persistence, heartbeat, повний доказ ізоляції та cleanup |
| Е2 | V9 без derotation, 62/62, ROS 310/310, історичний FCU image 9fd0c162… і camera.parm. [Результат](materials/v9/runtime/run/evidence/source-probe/SOURCE_RESULT.json) | **NOT TESTED** на погоджуваному профілі | Визначити еквівалентність і цільовий source-only профіль. Повторювати лише для відмінності, яку треба перевірити |
| Е3 | Synthetic TIMESYNC 7/7 і очікуване відхилення bad_domain. [Suite](materials/timesync/final-replay/replay-final/suite.json) | **NOT TESTED** для native same-session mapping | Погоджений clock-only маршрут, незалежні FCU brackets, applied anchors і межі часу |
| Е4 | Локальна ROS-доставка і synthetic wire replay покривають окремі частини. [Історична матриця](materials/phase1/PHASE1_FINAL_INTEGRATION_VALIDATION.md) | **BLOCKED** на цільовому маршруті. End-to-end **NOT TESTED** | Capture-only, два канали, integrity, дедлайни, original permission і доказ нуля vision egress |
| Е5 | Офлайн EKF3 PASS. Окремі історичні BIN містять ExternalNav aiding. V9 спостерігав EKF3 із GPS, VISP/VISV 0/0. [Історичні докази](materials/ekf3/EKF3_EXISTING_FUSION_EVIDENCE.md) | Estimator acceptance, fusion і точність **NOT TESTED** | Е4 PASS, окремий DISARMED-допуск та прямі estimator і синхронізовані GT-докази |

Е0 надає очікувані ідентичності для Е1. Часові мітки й gaps Е2 можна повторно використати для Е4 за збігу профілю й сесії. Е3 та Е4 можуть спиратися на одну погоджену сесію за достатності доказів обох критеріїв. Е5 має окрему межу vision ingress.

**Phase 1 — HOLD.** Не повторювати пройдені Gazebo/SITL, V9, TIMESYNC replay, EKF3 offline, декодування історичних BIN, Е0, тести і незалежні ревю прийнятих інструментів без нової конфігураційної розбіжності.
