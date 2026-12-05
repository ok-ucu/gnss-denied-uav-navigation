# Git ancestry

| Гілка / ревізія | SHA | Призначення |
|---|---|---|
| `gazebo-sitl-integration` | `1fb0afd39e39d661accaa90d135f3fdb23d0da7b` | Source-runtime baseline |
| `fix/legacy-ros-jazzy-bootstrap` | `b71c118638385897b6de88468fb91afe76b918dd` | ROS setup і nounset |
| `fix/legacy-vio-probe-shutdown` | `13906d34b42b6581a860918b19fb94d7f30ae4fc` | ROS observer shutdown і пряме володіння мостом |
| `fix/legacy-vio-orphan-reaping` | `13867c4a2284def8a87dd1d71e250f99a7e1bff9` | Docker init для physics |
| `evidence/legacy-source-runtime-20261204` | `8ed75ce0a51aa0abf1dfda636ce7b45e50803a7e` | Source-only PASS, evidence-only |
| `evidence/legacy-lateral-offline-20261204` | `670fb83028d54f2586626c5b80f3c0bf5b649f92` | Окреме ревю на `f2afe82dcf1a06b4020a058749f7dade6845e323` |
| `docs/legacy-cpython-gc-contract` | `1398c1599660683982e9515cdffb4a2e82d4d2ca` | Окрема документація і тест CPython від тієї ж lateral baseline |

Перевірений прямий ланцюжок source: `1fb0afd → b71c118 → 13906d3 → 13867c4`. Коміт `8ed75ce` має власну гілку від `1fb0afd`. Цей handoff — окремий docs/evidence commit від `13867c4`. Незакомічений lateral payload у scratch залишається на базі `f2afe82` з 10 modified та 7 untracked файлами. Його оригінальний patch і хеші доступні окремим пакетом `legacy-lateral-final-20261204.h7y0CGqO.zip`. Lateral payload та production checkout не змінювалися.
