# Матриця валідації

| Етап | Наявний доказ | Актуальний стан |
|---|---|---|
| Е0 | [Статичні ідентичності](e0/E0_RESULTS.md) | PASS у статичному обсязі. |
| Е1 | [Приймання gate і матриця findings](e1/reviews/final.md) | Технічний ACCEPTED. Target NOT TESTED. |
| Е2 | [62 фактичні критерії](e2/validation/E2_VALIDATION_MATRIX.csv) і [відмінності профілів](e2/parameter_comparison/E2_PARAMETER_PROFILE_DIFF.md) | V9 HISTORICAL PASS. R1 BLOCKED. |
| Е3 | [Ізольований synthetic TIMESYNC suite](e3_e4/timesync/final-replay/replay-final/suite.json) | R1 NOT TESTED. Потрібна штатна no-vision clock-only процедура та native FCU mapping. |
| Е4 | [Авторські критерії Е3/Е4](author_documents/AMD64_R1_DECISIONS_UK.md) | R1 NOT TESTED. Потрібні окрема зміна коду за авторським рішенням і capture-only докази. |
| Е5 | [Офлайн EKF3 і історичні докази](e5/EKF3_FINAL_VALIDATION.md) | R1 NOT TESTED. Потрібні Е4 PASS та окремий допуск. |

[Покомпонентний статус](PROJECT_STATUS_UK.md) · [Попередня інтеграційна матриця](historical_handoff/PHASE1_FINAL_INTEGRATION_VALIDATION.md)
