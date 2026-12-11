# E1/E2 на стенді AMD64-R1: як запустити й завершити

Посібник для оператора стенда: Linux amd64, дискретна NVIDIA, Docker. Критерії E1/E2 описані в [AMD64_R1_DECISIONS_UK.md](AMD64_R1_DECISIONS_UK.md) і [AMD64_R1_E2_DECISION_UK.md](AMD64_R1_E2_DECISION_UK.md). Цей документ їх не змінює.

## Навіщо

- **E1** доводить, що інтегрований стек (physics + FCU [польотний контролер]) стартує ізольовано, із правильною прошивкою та параметрами, лишається DISARMED і не отримує жодного vision-повідомлення.
- **E2** повторює те саме разом із джерелом VIO [візуально-інерційна одометрія]: 3 прогони по 60 с і 1 прогін 300 с.

Обидва етапи спираються на журнал DataFlash FCU. Тому журнал має бути повним:
- без пропущених байтів;
- з цілим останнім записом;
- з `DSF.Dp=0`;
- з покриттям усього проміжку перевірок.

## Чому потрібна нова прошивка FCU

Прошивка `d8c8aa…` (образ `9fd0c162…`) не може пройти ці критерії з двох причин:

1. **Обрізаний хвіст.** На SIGTERM SITL виходив, не дописавши буфер журналу, тому останній запис обрізався.
2. **Стартова втрата.** Під час відкриття журналу відкидався опис формату `SIM2`, що давало `DSF.Dp=1`.

Обидві проблеми виправлено патчами прошивки (рішення 2026-12-09):
- `linux_gpu/SITL_LOG_DRAIN_ON_EXIT.patch`;
- `linux_gpu/SITL_STARTUP_FMT_NO_DROP.patch`.

Перевірено на тестовій машині: 8 із 8 зупинок мали цілий хвіст і `Dp=0`.

## Кроки

Усе виконується з кореня репозиторію, на чистому закоміченому дереві.

```bash
# 1. Перевірка машини (один раз)
nvidia-smi --query-gpu=name,driver_version --format=csv,noheader
test -f /usr/share/glvnd/egl_vendor.d/10_nvidia.json && echo EGL-OK
docker info --format '{{.Runtimes}}' | grep -q nvidia && echo TOOLKIT-OK
docker compose version

# 2. Перебудова образу FCU з патчами (~20–40 хв), оновлення маніфесту.
#    Записи MAVROS і overlay беруться з образу transport із маніфесту, змінюється лише FCU.
#    Образи physics і transport з маніфесту мають бути на машині (docker image inspect).
#    Варіант: --base-candidate <чинний перевірений кандидат>.json бере їх із того кандидата.
bash integration/e1_gate/rebuild_fcu_image.sh --id 20261210a --dry-run
bash integration/e1_gate/rebuild_fcu_image.sh --id 20261210a
git diff integration/e1_gate/AMD64_R1_MANIFEST.json   # рівно 3 рядки: images.fcu, firmware.sha256, retired_images
git commit -am "chore(e1-gate): pin FCU image with DataFlash log patches"

# 3. E1 і серія E2 (кандидата друкує крок 2)
bash integration/e1_gate/run_e1_e2_series.sh --date 20261210 \
  --runtime-candidate integration/linux_gpu_runs/fcu-rebuild-20261210a/candidate.json --dry-run
bash integration/e1_gate/run_e1_e2_series.sh --date 20261210 \
  --runtime-candidate integration/linux_gpu_runs/fcu-rebuild-20261210a/candidate.json
```

Підсумок серії пишеться в `integration/linux_gpu_runs/SERIES-<дата>-<суфікс>.txt`. Коди виходу:
- `0` — усе PASS;
- `1` — FAIL;
- `2` — NOT TESTED або BLOCKED.

Серія зупиняється на першому ненульовому коді виходу і сама нічого не повторює. Для повтору задайте новий `--suffix`. Щоб запустити лише один етап: `--only e1` або `--only e2`.

### Мережі Docker

Кожен прогін гейта (E1–E5) створює власну мережу `gnss-gpu-<run-id>` або `gnss-p1-integrated-<run-id>`, і гейти її не видаляють. Після кількох десятків прогонів Docker вичерпує пул адрес, і наступний прогін не стартує: `all predefined address pools have been fully subnetted` у `evidence/source-up.stderr.txt` (так сталося з `20261211-e2dlong`). Перед стартом серія сама перевіряє, що Docker може створити потрібну кількість мереж (`gate_networks.py --check-capacity`), і зупиняється на preflight, якщо ні.

```bash
python3 -B integration/e1_gate/gate_networks.py            # список: що можна видалити, що ні
python3 -B integration/e1_gate/gate_networks.py --prune    # видалити мережі гейтів без працюючих контейнерів
python3 -B integration/e1_gate/gate_networks.py --check-capacity 4   # перед серією E3/E4 (4 прогони)
```

`--prune` видаляє лише мережі з іменами гейтів, до яких не підключено жодного працюючого контейнера, і спершу записує їхній `docker network inspect` у `integration/linux_gpu_runs/network-prune/<UTC>.json`. Мережі інших проєктів, контейнери, образи й томи не змінюються. Докази прогонів лишаються в `integration/linux_gpu_runs/`.

## Як зупиняється

Вручну нічого зупиняти не треба. Після перевірок гейт робить так:
1. Чекає, доки журнал FCU покриє кінець перевірок. Опора — траса `evidence/applied.csv`, ліміт 900 с, а якщо журнал 120 с не росте, очікування припиняється.
2. Зупиняє FCU за повним ID (`docker stop --time 30`). Прошивка дописує журнал і друкує `Logger drained on exit: N bytes`, потім `Exitting`.
3. Зупиняє Physics.
4. Записує атестацію в `evidence/SITL_STOP.json`.

Якщо перевірки не завершились (порушення, збій), FCU зупиняється одразу, без очікування журналу.

Ctrl+C або SIGTERM допустимі: контейнери однаково зупиняться, а прогін стане NOT TESTED.

Якщо гейт аварійно впав, а FCU ще працює:

```bash
python3 -B integration/e1_gate/sitl_stop.py --run-dir integration/linux_gpu_runs/<run-id> --container <повний ID FCU>
```

Такий прогін повторити з новим ID.

## Поради оператору (з досвіду приймання 10–11.12.2026)

- **zsh і коментарі.** У zsh рядок `# …` у вставленому блоці команд не є коментарем, і команда падає (`fatal: ambiguous argument '#'`). Один раз виконайте `setopt interactivecomments` або вставляйте команди без коментарів.
- **Worktree і `main`.** Якщо `main` відкрита в іншому worktree, `git switch main` не спрацює. Ставайте на свіжий `main` так: `git fetch origin && git switch --detach origin/main`.
- **Логи — поза репозиторієм.** Лог перебудови чи будь-який інший файл у корені репозиторію робить дерево «брудним», і наступний гейт зупиниться на `working tree not clean`. Пишіть логи в `~` (наприклад, `tee ~/rebuild-physics-<id>.log`).
- **Повтори — з новими ID.** Гейти не перезаписують каталоги прогонів. Для повторної серії беріть новий `--suffix` (E1/E2) або новий `--run-id` (E3–E5), навіть якщо дата та сама.
- **Гейти потребують закоміченого дерева.** Щоб перевірити зміну до push, зробіть локальний коміт в окремій гілці; push і PR — лише після PASS. Після злиття переконайтеся, що вміст `main` збігається з перевіреним комітом: `git diff <перевірений коміт> <коміт злиття> --stat` має бути порожнім.
- **Мережі Docker.** Прибирайте їх інструментом `gate_networks.py --prune` (див. «Мережі Docker»). `docker network prune` видаляє **всі** невикористані мережі, зокрема мережі інших проєктів на цій машині.

## Як читати підсумок

Норма для кожного прогону:

`PASS  stop=GRACEFUL coverage=PASS exit=0 parsed=PASS covers=PASS drops=0`

| Симптом | Що означає | Що робити |
|---|---|---|
| `BLOCKED: Runtime candidate images differ from manifest` | маніфест не оновлено або не закомічено | повторити крок 2 |
| `stop=NOT GRACEFUL`, `exit=137` | FCU не вийшов за 30 с і отримав SIGKILL | глянути `evidence/sitl-stop-logs.txt`; SITL обробляє SIGTERM лише в основному циклі, тож причиною може бути відсутність physics або клієнта на serial0 |
| `stop=NOT GRACEFUL`, `exit=0`, немає рядка `Logger drained` | у контейнері стара прошивка | перевірити `images.fcu` і кандидата |
| `coverage=NOT TESTED` | журнал не дійшов до кінця перевірок | `drain_error` у `SITL_STOP.json`; часто це зупинена physics |
| `parsed=FAIL` | у BIN пропущені байти або обрізаний запис | зберегти прогін, повідомити розробникам |
| `drops` > 0 | реальна втрата записів DataFlash | FAIL за критерієм, повідомити розробникам |
| `PREFLIGHT: Docker cannot create N networks` або `all predefined address pools have been fully subnetted` | вичерпано пул мереж Docker | `gate_networks.py --prune`, потім повторити з новим `--suffix` |
