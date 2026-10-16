# 2026-10-16 Drive register comparison, 9 motors (hardware, read-only SDO)

**Category:** hardware. The operator ran `scratch/param_dump_readonly.py` on the laptop (two SOULDE USB2CAN boards moved from the AAEON, dog powered, no motion). The script sends only SDO upload frames (0x40/0x60/0x70/0x80 to 0x601-0x67F); refused frames: 0 on both boards. No NMT (`auto_preop=False`).

## Conditions

- Front board `394F354B3035`: nodes 4, 10, 11, 12. Rear board `397E354C3035`: nodes 1, 2, 3, 7, 8, 9.
- `read_all("eep")` and `read_all("ram")`, 288 registers each.
- Node 1: `SdoTimeoutError: node 1: no SDO reply in 1.0s` (not read). Nodes 5 and 6 are not on the dog.
- Raw dumps: `2026-10-16_param_dump_front.json`, `2026-10-16_param_dump_rear.json`. Compare output: `2026-10-16_param_compare_9_motors.txt`.

## Results

EEP and RAM differ in the same 16 registers with the same values (EEP = RAM on every node).

| Register | Name (mit_hmi `params.json`) | Values |
|---|---|---|
| 09-19 | node ID | equals the node number |
| 07-23 | MIT_PMax | 0 on 2, 4, 7, 8, 10; 32 on 3, 9, 11, 12 |
| 07-25 | MIT_TMax | 0 on 2, 4, 7, 8, 10; 600 on 3, 9, 11, 12 |
| 03-01 | UNKNOWN | 1000 on 4, 7, 8, 10; 60 on 9, 11, 12; 1500 on 2; 100 on 3 |
| 03-05 | M1 digital duty segment 0 | 100 on 2, 4, 7, 8, 10, 11, 12; 500 on 3, 9 |
| 01-23 | UNKNOWN | 65535 on 8, 10, 11, 12; 1 on 4, 7; 0 on 2; 65534 on 3; 2 on 9 |
| 01-24 | UNKNOWN | different on every node except 11 = 12 (48889) |
| 01-10, 01-31, 04-01, 04-09, 05-30, 06-27, 06-29, 09-25, 09-27 | 01-31 KT constant, 05-30 MIT mode protection, others UNKNOWN | node 3 differs from all others (see the .txt) |

- Firmware: node 3 `OMS2MD1V100b 2026052510Test`, all others `OMS2MD1V100b 2026070210T11`.

## Not verified

- Node 1 (no SDO reply this run).
- Meaning of the registers marked UNKNOWN; whether the differences are intended.
