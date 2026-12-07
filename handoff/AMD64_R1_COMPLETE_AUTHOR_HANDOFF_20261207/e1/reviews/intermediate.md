# AMD64-R1 E1 · завершальне технічне ревю

**CHANGES REQUIRED.** Чотири findings закрито у визначених межах. Finding 3 залишається відкритим через відтворений PASS на суперечливій фінальній ідентичності ELF.

Перевірена реалізація `2f4ba811d3011028f68e2a895d03fff5d128d03b`, tree `3608484ca8345c403188185eb03198201aa21609`. SHA-256 маніфесту `1ffdd7097c56c6b78f6a0d136ce44ef008bd8bca22dfd3e0217243c6565b1719`. Переглянуто [diff](https://github.com/ok-ucu/gnss-denied-uav-navigation/compare/dac80b946d13be64b711ed9e537680a576e4c452...2f4ba811d3011028f68e2a895d03fff5d128d03b), рішення автора, матрицю, регресії та сирі журнали. [Closure evidence](https://github.com/ok-ucu/gnss-denied-uav-navigation/tree/fe9ce5334937602b51aa06ba7ea740702de4cf3f/evidence/amd64-r1-e1-final-closure)

| Finding | Статус | Доказ |
|---|---|---|
| 1 · Branch identity | **CLOSED** | Рішення A визначає перевірку власником допуску. Gate зберігає прив'язку HEAD/manifest. Фактична перевірка власником допуску залишається окремою дією. |
| 2 · Heartbeat/TCP | **CLOSED** | `test_failed_heartbeat_with_pass_text`, `test_missing_tcp`, `test_partial_tcp_snapshot` і `test_incomplete_heartbeat` покривають відомі хибні PASS. Серія знімків має межі часової спостережуваності. |
| 3 · Final identity | **OPEN** | Регресії для змінених, відсутніх і повторних хешів параметрів пройшли. Парсер бере тільки перший рядок секції `exe_sha`, тому ігнорує суперечливий другий хеш того самого файла. Відтворено E1.3 PASS і загальний PASS/0 на фінальному свідченні. [Код](https://github.com/ok-ucu/gnss-denied-uav-navigation/blob/2f4ba811d3011028f68e2a895d03fff5d128d03b/integration/e1_gate/run_e1_gate.py#L300-L327) |
| 4 · DataFlash | **CLOSED** | `test_missing_drop_counter` залишає неповний доказ NOT TESTED, `test_malformed_parm_still_writes_report` підтверджує FAIL парсера і збереження звіту. |
| 5 · Cleanup | **CLOSED** | Mock підтверджує відновлення ID після втрати відповіді й відмову за суперечливої ідентичності або невідомого термінального стану. Реальний fixture відхилив чужий маркер, підтвердив stop двох власних ID і порожній residue. Процеси завершилися з кодом 137. Реальний timeout Docker не інжектувався. [Сирий Docker-журнал](https://github.com/ok-ucu/gnss-denied-uav-navigation/blob/2f4ba811d3011028f68e2a895d03fff5d128d03b/evidence/amd64-r1-e1-corrections/remaining-docker.raw.log.gz) |

Збережений прогін містить 26 авторських і 18 регресійних тестів, разом 44 PASS, 0 FAIL, 0 ERROR, 0 SKIP. У цьому ревю виконано лише один додатковий вузький mock-контрприклад, без Docker. [Збережений журнал 44 тестів](https://github.com/ok-ucu/gnss-denied-uav-navigation/blob/fe9ce5334937602b51aa06ba7ea740702de4cf3f/evidence/amd64-r1-e1-final-closure/offline-44.log)

## Контрприклад для finding 3

Виконати з кореня checkout точного source SHA.

```sh
PYTHONPATH=integration/e1_gate python3 -B - <<'PY'
from unittest.mock import patch
import run_e1_gate as gate
from test_review_corrections import synthetic_execute

original = gate.parse_live_identity
is_final = iter((False, True))

def parse(text):
    if next(is_final):
        text = text.replace('### exe_link\n', '0' * 64 + '  /proc/1/exe\n### exe_link\n', 1)
    return original(text)

with patch.object(gate, 'parse_live_identity', side_effect=parse):
    result, report, _ = synthetic_execute('clean')
print(result, report['criteria']['E1.3_live_identity'], report['errors'])
assert result == ('PASS', 0)
PY
```

Фактично `('PASS', 0) PASS []`. Очікувано суперечливий доказ має дати результат, відмінний від PASS. Для закриття потрібні перевірка одноелементної секції digest і регресія на два різні SHA-256 одного ELF у фінальному знімку.

Рішення автора щодо Е2 враховано без ревю Е2. Технічний verdict не є підписом відповідального рецензента чи runtime-допуском. Цільовий Е1 — NOT TESTED. Phase 1 — HOLD.
