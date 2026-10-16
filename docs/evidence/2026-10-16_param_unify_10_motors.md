# 2026-10-16 Drive register unification, 10 motors (hardware, operator-run SDO EEPROM writes)

**Category:** hardware. The operator authorized the change (「幫我改成最合理統一的參數」, then 「通過」) and ran `param_unify.py` (copy: `2026-10-16_param_unify.py`) on the laptop with the rear SOULDE board `397E354C3035`. The script's send guard allows SDO uploads and, with `--write`, only 2-byte expedited downloads to the EEP address of a planned register. No RAM write, no NMT, no motion. The operator then power-cycled the motors and re-read both boards with `param_dump_readonly.py`.

Before: `2026-10-16_param_compare_9_motors.md` (node 1 was read later in the dry run).

## Plan (raw values)

- All nodes: `01-10`=0, `01-31`=910, `03-05`=100, `04-01`=2000, `04-09`=2000, `05-30`=1, `06-29`=2017, `09-27`=4368.
- `03-01`: 1000 on hip/thigh nodes 1, 2, 4, 7, 8, 10; 60 on calf nodes 3, 9, 11, 12.
- Not touched: `09-19` (node id), `01-23`/`01-24` (per-motor external encoder position calibration, DRIVERLIST OMS2MD1 V0100), `07-23`..`07-25` (MIT ranges by joint type, match `config/motors.json`), `01-11`, `09-25` and `06-27` (reserved).

## Writes (log `2026-10-16_param_unify_write_rear.txt`, read-back checked by `write_many`)

| Node | Written (old -> new) |
|---|---|
| 3 | `01-10` 2->0, `03-01` 100->60, `03-05` 500->100, `04-01` 100->2000, `04-09` 100->2000, `06-29` 0->2017, `09-27` 4352->4368 |
| 9 | `03-05` 500->100 |
| 2 | `03-01` 1500->1000 |

- Node 3 (firmware `OMS2MD1V100b 2026052510Test`): `01-31` and `05-30` have drive range 0..0, so they were skipped. A first write attempt stopped at this range check before sending any download.
- Nodes 1, 4, 7, 8, 10, 11, 12 already matched the plan (dry run, `same` on every planned register).

## After power cycle (`2026-10-16_param_compare_after_unify.txt`; dumps `*_after_unify.json`; refused frames 0; all 10 nodes read)

EEP = RAM on every node; the RAM values show the new EEP values were loaded at power-up. Registers that still differ:

- `09-19` node id; `01-23`/`01-24` per-motor calibration (not touched).
- `07-23`/`07-25` and `03-01`: two groups, calf (3, 9, 11, 12) and hip/thigh (1, 2, 4, 7, 8, 10).
- Node 3 only: `01-31`=0, `05-30`=0 (firmware range 0..0), `06-27`=0 and `09-25`=8738 (reserved, not touched). Firmware still differs.

## Not verified

- Effect of the changed values on CiA402 motion: node 3 and 9 `03-05` lowered from 500 to 100 (duty segment 0); no motion run after the change, no loaded test.
- Meaning of `09-25`/`06-27` and whether node 3's firmware should be updated (vendor question).
- Nodes 11 and 12 have identical `01-23`/`01-24` (65535/48889); cause UNKNOWN.
