# Непідтверджені твердження

- **Початковий тригер worker_fault у vioprobe4 — UNKNOWN.** У збереженому runtime видно 154,423 мс wall span головного потоку, останній прийнятий IPC sequence 12231 та кінцеву різницю лічильників 32. Немає ідентичності першого writer, GC trace, стану drain у потрібному вікні або worker exit code. Ланцюжок gen-2 GC → GIL stall → `queue.Full` залишається гіпотезою. Нові поля архіву не додають ретроспективних доказів.
- **RTX 4090, 60–200 с стендові PASS, RSS і GC latency** наведено в супровідних описах. Первинних журналів, профілів і згаданого stand-run пакета в архіві немає. Поточні офлайн-результати їх не верифікують.
- **Підпис про safety-owner decision і Raspberry Pi runtime.** Незалежного погодження політики GC в архіві не встановлено. Фізична платформа і тривалі ефекти зміни GC мають статус NOT TESTED.
- **Відновлення після історичного spatial-coverage збою.** Наявні синтетичні pitch/roll тести стосуються fixture. Покадрові історичні записи й незалежне відтворення відсутні.
- **Виправлення тривалої availability.** Rolling fixtures, ordered IPC та профільні тести пройшли, але з них не випливає результат реальної доставки, source continuity чи споживання пам’яті на повній установці. Після нових доказів оцініть окремо першопричину, поведінкові зміни й acceptance.

Докази vioprobe4: [аналіз](../legacy-vio-worker-fault-analysis-20261205/IMU_WORKER_FINDINGS.md), [штатний SOURCE_RESULT.json](../../../../handoff/legacy-phase1-20261205/evidence/legacy-vio-orphan-reaping-validation-20261205/evidence/source-probe/SOURCE_RESULT.json). Аналіз виконано без нових runtime прогонів.
