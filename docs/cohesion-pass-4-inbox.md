# Cohesion pass 4: inbox

Follow-ups left open at the end of pass 4 (Phase 5 landed or decided
everything else; docs/cohesion-pass-4.md "Outcome" lists what landed and
what was decided against). One line of reason each. Delete items as they
land. Wave 6 (lane G) landed the audit/removal-sweep gaps, `hw::AmbaVocab`
(`From<NotAmba>`), the hotplug link check's `Gone`, and igb's QEMU
`phy_cfg_done` bound.

## Harness
- Per-operation MMIO counts in the QEMU metrics summary (P4-f's last
  part): needs every scenario's register block wrapped in `probe::Traced`.
  The one central place (`bus::bar`) returns `VolatileMmio`, named 81
  times across the scenario files; changing its type breaks every family's
  scenario, including the ones other wave-6 lanes were writing. Do it in
  a pass with no concurrent scenario authors, one edit per scenario file.

## Drivers
- e1000e statistics on `intel_eth::stats`: its update is not a register
  table (PHY-read collision counters under the semaphore on 82577+, `COLC`
  as a delta, per-family lists); needs a per-family read plan first.
- r8169 RTL8127 RSS: a shadow of rx buffer addresses for
  `reset_descriptors` (Linux `rx_buf_dma_addr[]`) belongs with RSS
  support, which the driver does not have yet.
- igb: `AutoReadDone` also times out once per QEMU run (10 ms, logged
  only); a QEMU bound like `phy_cfg_done`'s would drop it.
- i2c-designware keeps its own `lpss.rs` and LPSS id rows; retire them in
  favour of `intel-lpss` (a cross-check test keeps the 190 rows equal).
- megaraid-sas `IoQueue` has `state()` but no `from_parts`.

## Wave 6 follow-ups
- `subsys/iommu`: smmu-v3 and intel-iommu READMEs each map their shape
  (Controller / invalidation queue / `Domain` + `Flush` / attach) onto
  the other's; lift the trait once both are reviewed side by side.
- smmu-v3: `GERRORN` is acknowledged from both `IrqHandle` and `CmdQueue`;
  concurrent acks on two CPUs can lose one (the error re-raises once).
  Give one context sole ownership of the acknowledge.
- SFF-8472 codec lives in ixgbe's `wire::sfp`; move to a spec crate when
  a second family needs it.
