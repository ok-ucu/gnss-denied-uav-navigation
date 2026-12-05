# DISARMED VIO source validation · 2026-12-05

**VIO source FAIL. Startup PASS. Cleanup PASS. Phase 1 HOLD.**

Виконано один погоджений прогін `20261205-vioprobe1` на `1fb0afd39e39d661accaa90d135f3fdb23d0da7b` зі штатними `--execute --probe`. Обидва погоджені image ID збіглися. Рішення ґрунтувалося на прямому письмовому погодженні в розмові й підтвердженому авторстві Linux handoff у Git. Поле ролі лишилося шаблоном. Незалежної автентифікації погодження не виконувалося.

Gazebo та SITL стартували. Launcher пройшов renderer, isolation, native topic і source preflight. Expected-source DISARMED heartbeat зафіксовано перед запуском probe. Перша відмова сталася в shell bootstrap probe до OFF/ON/OFF, незалежного приймача й створення `SOURCE_RESULT.json`. Точний stderr:

```text
/opt/ros/jazzy/setup.bash: line 8: AMENT_TRACE_SETUP_FILES: unbound variable
```

`integration/run_vio_source_probe.sh:4` вмикає `set -euo pipefail`. Рядок 21 завантажує ROS setup під активним `nounset`. Батьківський launcher зафіксував `source-probe failed (exit 1); STOP, evidence retained`, скопіював артефакти і штатно зупинив обидва контейнери. Окремий post-probe heartbeat не виконувався на цій гілці помилки. VIO, незалежна підписка і критерії безперервності **NOT TESTED**. Правки й повторний запуск не виконувалися.

`launcher.log` містить остаточний exit code. `evidence/source-probe.stderr.txt` містить оригінальний stderr. `evidence/SOURCE_RUNTIME_RESULT.json` містить verdict parent. `terminal-status.jsonl` і окремі timestamped stdout/stderr зібрано після зупинки.
