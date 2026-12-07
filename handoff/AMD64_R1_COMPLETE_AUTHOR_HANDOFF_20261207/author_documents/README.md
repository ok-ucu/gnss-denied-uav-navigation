# E1 gate · AMD64-R1

Standard E1 entry point for the amd64 integrated stack. Decisions, procedure,
E1–E5 criteria and admission rules: [AMD64_R1_DECISIONS_UK.md](AMD64_R1_DECISIONS_UK.md).

- `AMD64_R1_MANIFEST.json` – supported configuration; the gate requires its SHA-256.
- `run_e1_gate.py` – starts only `physics` + `fcu` of `phase1.compose.yaml` (NVIDIA overlay),
  proves isolation, live identity, applied parameters, DISARMED and zero vision ingress
  (FCU DataFlash with `VISO_TYPE 1`), stops only owned containers by full ID.
  Without `--execute` it prepares only. `--execute` needs a private approval file
  (`E1_APPROVAL.template.json`). Exit 0 PASS, 1 FAIL, 2 BLOCKED/NOT TESTED.
- `dataflash.py` – dependency-free DataFlash reader and E1 witness analysis.
- Offline tests (no Docker): `python3 -B -m unittest discover -s integration/e1_gate -p 'test_*.py'`.

No transport/MAVROS/VIO, MAVLink writes, ARM/mode/PARAM_SET, image build/pull or
resource removal. Admission flags in code stay false; approval is per stage.
