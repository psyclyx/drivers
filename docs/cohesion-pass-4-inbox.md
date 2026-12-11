# Cohesion pass 4: inbox

Follow-ups left open at the end of pass 4 (Phase 5 landed or decided
everything else; docs/cohesion-pass-4.md "Outcome" lists what landed and
what was decided against). One line of reason each. Delete items as they
land.

## hw / probe
- Mapping `hw::NotAmba` into a crate's error: pl011 and pl031 carry a
  `Config::for_amba_regs` because `errors!` gives no hook for "this
  foreign error is `Gone`/`Unsupported::NotX`" (orphan rule on the alias).
  An `errors!` row form or a `From<NotAmba>` in `hw::Error` would let them
  write `Config::for_amba(AmbaId::identify(&regs)?, ..)`.

## Harness
- Per-operation MMIO counts in the QEMU metrics summary (P4-f's last
  part): needs every scenario's register block wrapped in `probe::Traced`,
  one edit per scenario file, owned by each family.
- igb times out on `PhyCfgDone` twice per QEMU run (100 ms each): QEMU's
  82576 never sets `EEMNGCTL.CFG_DONE`, and Linux likewise only logs the
  timeout. Harmless; a QEMU-specific `phy_cfg_done` bound in the scenario's
  `Config` would save the 200 ms.

## Drivers
- e1000e statistics on `intel_eth::stats`: its update is not a register
  table (PHY-read collision counters under the semaphore on 82577+, `COLC`
  as a delta, per-family lists); needs a per-family read plan first.
- r8169 RTL8127 RSS: a shadow of rx buffer addresses for
  `reset_descriptors` (Linux `rx_buf_dma_addr[]`) belongs with RSS
  support, which the driver does not have yet.
- Audit/removal-sweep gaps (missed by Phase 4): i2c-i801, i2c-designware,
  i2c-hid, bochs, simplefb have no `tests/audit.rs` / `Removal` sweep;
  igb's sweep still uses `GoneAfter` without `Sim::run_within`; i2c-hid's
  `tests/send.rs` uses private stubs, not `hw::testing::{ZeroMmio,
  ZeroConfig}`; i801 keeps `retries: u8` on `Config`, not `Retries`.
- pci `SlotPort::check_link` and the hotplug presence wait still treat an
  all-ones read as "not yet": a removed port waits out its bound and
  reports `LinkDown`, not `Gone` (behaviour change for hotplug; needs its
  own regression scenario).
