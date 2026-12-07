# Профілі параметрів

- V9 camera.parm з runtime evidence 08ed82ed1d2b825c66fc4cd2df8a4b2bef9149f8, SHA-256 `ea7b8412b15669e3aecc8a8609165d6a8d0e7b5d6d82aef11d12dce769efd5a5`.
- R1 externalnav.parm з експортера gate й ekf3_dry_run.parm, SHA-256 `750208a4362dcf9776e7c91a4b4888abbe3187586311b24d8f9c42e3ba305bac`, попередній файл, digest збігся з маніфестом.
- V9 порядок copter.parm → gazebo-iris.parm → camera.parm. R1 порядок copter.parm → gazebo-iris.parm → externalnav.parm.
- V9 BIN SHA-256 `6c11ce63f2a296acf13f6226b5ee4e3261c69cb6538a422b5b520a7c2b2a8b64`. Розібрано 1373 різних ключів PARM, статистика `{'bytes': 3842048, 'skipped_bytes': 0, 'truncated_tail': True}`. Усі три ключі camera.parm підтверджені.

| Parameter | V9 overlay | V9 BIN PARM | R1 overlay | Evidence source | Equivalence status |
|---|---|---|---|---|---|
| AHRS_EKF_TYPE | — | 3.0 | 3.0 | Overlay bytes + V9 PARM | UNPROVEN |
| EK3_ENABLE | — | 1.0 | 1.0 | Overlay bytes + V9 PARM | UNPROVEN |
| EK3_SRC1_POSXY | — | 3.0 | 6.0 | Overlay bytes + V9 PARM | UNPROVEN |
| EK3_SRC1_POSZ | — | 1.0 | 1.0 | Overlay bytes + V9 PARM | UNPROVEN |
| EK3_SRC1_VELXY | — | 3.0 | 6.0 | Overlay bytes + V9 PARM | UNPROVEN |
| EK3_SRC1_VELZ | — | 3.0 | 0.0 | Overlay bytes + V9 PARM | UNPROVEN |
| EK3_SRC1_YAW | — | 1.0 | 1.0 | Overlay bytes + V9 PARM | UNPROVEN |
| EK3_SRC_OPTIONS | — | 1.0 | 0.0 | Overlay bytes + V9 PARM | UNPROVEN |
| GPS_TYPE | — | 1.0 | 0.0 | Overlay bytes + V9 PARM | UNPROVEN |
| GPS_TYPE2 | — | 0.0 | 0.0 | Overlay bytes + V9 PARM | UNPROVEN |
| LOG_DISARMED | 1.0 | 1.0 | 1.0 | Overlay bytes + V9 PARM | IDENTICAL overlay |
| SERIAL0_PROTOCOL | 2.0 | 2.0 | 2.0 | Overlay bytes + V9 PARM | IDENTICAL overlay |
| SYSID_THISMAV | 1.0 | 1.0 | — | Overlay bytes + V9 PARM | UNPROVEN |
| VISO_ORIENT | — | — | 0.0 | Overlay bytes + V9 PARM | UNPROVEN |
| VISO_POS_X | — | — | 0.0 | Overlay bytes + V9 PARM | UNPROVEN |
| VISO_POS_Y | — | — | 0.0 | Overlay bytes + V9 PARM | UNPROVEN |
| VISO_POS_Z | — | — | 0.0 | Overlay bytes + V9 PARM | UNPROVEN |
| VISO_SCALE | — | — | 1.0 | Overlay bytes + V9 PARM | UNPROVEN |
| VISO_TYPE | — | 0.0 | 1.0 | Overlay bytes + V9 PARM | UNPROVEN |

Додано 16, видалено 1, змінено спільних значень 0. R1 applied PARM відсутні.

```diff
--- V9/camera.parm
+++ R1/externalnav.parm
@@ -1,3 +1,26 @@
+# REVIEW ONLY. ArduCopter4.4.4 isolated-copy candidate. Never auto-apply.
+# Horizontal ExternalNav; retain baro and compass. GT-height VIO is a test aid.
+AHRS_EKF_TYPE 3
+EK3_ENABLE 1
+# Fuse only the selected source set; prevent other velocity sets from mixing.
+EK3_SRC_OPTIONS 0
+EK3_SRC1_POSXY 6
+EK3_SRC1_VELXY 6
+EK3_SRC1_POSZ 1
+EK3_SRC1_VELZ 0
+EK3_SRC1_YAW 1
+VISO_TYPE 1
+VISO_SCALE 1
+VISO_ORIENT 0
+# Input is already body-referenced; do not apply camera lever arm twice.
+VISO_POS_X 0
+VISO_POS_Y 0
+VISO_POS_Z 0
+# 4.4.4 uses GPS_TYPE, not GPS1_TYPE. Apply only to a separate disposable FCU.
+GPS_TYPE 0
+GPS_TYPE2 0
+# Intentionally no calibrated VISO_DELAY_MS/VEL_M_NSE/POS_M_NSE/YAW_M_NSE here.
+# They require measured timing/noise and explicit approval; defaults are not calibration.
+
 SERIAL0_PROTOCOL 2
 LOG_DISARMED 1
-SYSID_THISMAV 1
```
