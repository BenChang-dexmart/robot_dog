# 2026-10-15 ~13:51 CST — cleanup after the 13:38 AAEON autostart check (hardware)

Follows `2026-10-15_aaeon_autostart_wired_check_1338.md` (its "Cleanup" section points here).

- After two more cable re-plugs (IPC uptime ~800 s, same boot as the 13:38 check): the DRT2-12 waiter's log ended at
  `## start uptime 436.72` (the USB2CAN boards never appeared, so it sent nothing); it was stopped.
  `dexmart-robot`, `dexmart-can` still active.
- Removed: `~/.ssh/authorized_keys`, `~/dexmart_check.sh`, `~/dexmart_check.log`, `~/dexmart_diag*.txt`,
  `~/dexmart_drt2_12.sh`, `~/dexmart_drt2_12.log`, `~/dexmart_drt2_12_*.json`. `~/.ssh/` is empty; a key login now
  fails with `Permission denied (publickey,password)`.
- Left on the IPC: the ros2 CLI logs of this check under `~/.ros/log`. Laptop `disable_ipv6` stays 0 until the next
  re-plug or reboot (operator's).
- Pitfall: the first cleanup attempt ran `pkill -f "bash /home/aaeon/dexmart_drt2_12.sh"` over SSH; the pattern also
  matched the SSH command line itself, so the cleanup shell killed itself before `rm`. Writing the pattern as
  `[d]exmart` fixed it.
- Logs copied to the laptop before cleanup: `scratch/aaeon_check_20261015_eve/` (not in git).
