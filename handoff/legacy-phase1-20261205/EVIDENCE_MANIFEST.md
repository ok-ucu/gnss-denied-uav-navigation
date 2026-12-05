# Маніфест доказів

Оригінали збережено в директорії спільної робочої станції `/home/<operator>/visual/`. ZIP перевірено на цілісність. За межами станції оригінали доступні через оператора. Git містить копії журналів для ревю та локального відтворення аналізу.

| Evidence directory / Git subdirectory | Original ZIP | Bytes | SHA-256 |
|---|---|---:|---|
| [legacy-simulation-bringup-20261204](evidence/legacy-simulation-bringup-20261204/) | `legacy-simulation-bringup-20261204.zip` | 61993 | `2fbb5a0bedf76ed7782c094e5cd9903053e3b63797e12a27d52b8f828edba9c5` |
| [legacy-simulation-blockers-20261204](evidence/legacy-simulation-blockers-20261204/) | `legacy-simulation-blockers-20261204.zip` | 249667 | `968bae27c39b5a3efb962d7f53173a684650d6aa066ddb13715099498c13ab06` |
| [legacy-runtime-admission-request-20261204](evidence/legacy-runtime-admission-request-20261204/) | `legacy-runtime-admission-request-20261204.zip` | 9700 | `0573ee47721111e80fa5911d3638f9de5380e26e0743e358c0d413383188c200` |
| [legacy-source-runtime-20261204](evidence/legacy-source-runtime-20261204/) | `legacy-source-runtime-20261204.zip` | 93340 | `dd2f1ba44802965dca796841fb5f8c4cf6aa14eb4e01c3edc8c48b21ba733d56` |
| [legacy-vio-source-validation-20261205](evidence/legacy-vio-source-validation-20261205/) | `legacy-vio-source-validation-20261205.zip` | 91362 | `4a66fd7287d341836469e6ba04cc69e2455dffd569d9b88d3a1be788c2205490` |
| [legacy-ros-init-repair-20261205](evidence/legacy-ros-init-repair-20261205/) | `legacy-ros-init-repair-20261205.zip` | 7130 | `16da9c6fdb8eeffbc7bd17a6df5e481dc4324178e93897d8580a03fd6bb6ba50` |
| [legacy-vio-ros-bootstrap-validation-20261205](evidence/legacy-vio-ros-bootstrap-validation-20261205/) | `legacy-vio-ros-bootstrap-validation-20261205.zip` | 8621501 | `501e9beab22d94bb90a5345c48038fcf7569267eed5abd7763e4e188d3df8f9d` |
| [legacy-vio-cleanup-repair-20261205](evidence/legacy-vio-cleanup-repair-20261205/) | `legacy-vio-cleanup-repair-20261205.zip` | 23068 | `3bac63feed3cd901ac4ae673a9fe36cf4d77d1e89c23e35c21cfce839f355dd7` |
| [legacy-vio-cleanup-validation-20261205](evidence/legacy-vio-cleanup-validation-20261205/) | `legacy-vio-cleanup-validation-20261205.zip` | 9244007 | `56c51ae2b3e39c8c040a5e7971ba541bf523eaac61ad8e7981a2cfa4feea3c54` |
| [legacy-vio-zombie-repair-20261205](evidence/legacy-vio-zombie-repair-20261205/) | `legacy-vio-zombie-repair-20261205.zip` | 12408 | `e2f587caecce2700369900345dc10699cf6d9909f4cff64577077ffb42915e08` |
| [legacy-vio-orphan-reaping-validation-20261205](evidence/legacy-vio-orphan-reaping-validation-20261205/) | `legacy-vio-orphan-reaping-validation-20261205.zip` | 7845509 | `c4a8da60c9e098b40e57419da2914812c1a8121207631b9aa66e447ba2b79b27` |
| [legacy-vio-worker-fault-analysis-20261205](evidence/legacy-vio-worker-fault-analysis-20261205/) | `legacy-vio-worker-fault-analysis-20261205.zip` | 12408 | `916e1cab25fc5dc6f743c4944acbfc02110e062f6bdd7fbfb31a551360ff759e` |

Файли MAVLink TCP збережено побайтово. Вони містять heartbeat, timesync і повідомлення про симульований дім. Текстові копії приховують локальні домашні шляхи та персональні ідентифікатори. Точні зміни копій наведено в [PUBLICATION_COPY.txt](PUBLICATION_COPY.txt). Контрольні суми Git-копій у [SHA256SUMS](SHA256SUMS).

Окремі lateral review архіви й контрольні суми наведено в [ARCHIVES.sha256](lateral-review-only/ARCHIVES.sha256). У handoff включено [diff документації й контрактного тесту CPython](lateral-review-only/cpython-doc-test.diff). Незакомічений lateral payload залишається окремо.
