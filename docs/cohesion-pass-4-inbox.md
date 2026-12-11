# Cohesion pass 4: Phase 4/5 inbox

Follow-ups reported by Phase 3 agents, collected for the Phase 4 and 5 briefs.
Delete items as they land.

## hw additions requested
- `hw::testing`: a `Sync` no-op register block for `assert_send` tests
  (`ArrayMmio` is `Cell`-based, so futures over it aren't `Send`). Asked by
  F1, F5, F7.
- `wait::until` with an async probe or a back-off variant: hda
  `sync_power_state`, ufs `fDeviceInit`, sdhci ACMD41/CMD1/CMD13 loops emit
  no wait events today (F1, F7).
- `errors!` should carry a row's `#[cfg]` onto its match arms, so virtio's
  per-class wire modules can be feature-gated (F7).
- Config-space waits: `wait::field`/`bit` take `Mmio`; a `PciConfig` variant
  would let pci waits report `Gone` (F8).
- Vendor ids hda keeps locally → `hw::pci::vendor`: SI, AL, CMEDIA, RDC,
  GLENFLY, TERADICI, LISUAN (F7).

## Cross-family adoption (plan P4-a..d)
- usb-model BOT/UAS disks, ufs-model, virtio-model → `spec/scsi/model`
  (default raises a power-on unit attention; set
  `power_on_unit_attention: false` where a transport test doesn't expect it).
- pure-usb HID boot driver → `spec/hid`.
- ipmi BCD → `spec/rtc`.
- pl011 `Config::for_regs` → match pl031 (`AmbaId::read_from(..).and_then(Config::for_amba)`)
  (sent to F6 during Phase 3; check it landed).

## Audit / correctness (P4-e)
- probe fence/sync audit tests for every driver (ahci, ufs, sdhci have
  `unordered` rows ready). hda and nvme already assert clean.
- `base/probe/src/lib.rs` and `README.md` still say nvme has no `regs!` map and
  list the two (now fixed) nvme fence findings.

## Harness
- `concurrent_bring_up` interleave check is timing-dependent on aarch64: QEMU's
  NVMe can finish bring-up in pass 0. Make the assertion robust (F1).
- qemu-scenarios: unused-dependency warning for `scsi` on x86 (F7).

## Smaller items
- i8042: `// linux:` citations on the new `hw::ignore` calls (F5).
- uart8250: no register map for regshift-2 ports (F5).
- hda `CTX_WORKAROUND` 80 µs delay before reading the RIRB has no sync form in
  `on_irq` (F7).
- Two virtio tests match `sim::Access` by hand; `sim::trace` lacks read/fence
  queries (probe::query has them — re-export) (F7).
- nvme `IoQueuePair` `state()`/`from_parts` (D5.7) (F1).
- ufs: dedicated device-management hardware queue (F1).
- Re-run Miri for pci (F8).
- READMEs: bench numbers predate this pass; mark them as such rather than
  re-running (owner: no benchmark runs).

## Phase 5
- Repeated `Sleep + Barrier + Diag` bounds → `Hal` once it's the blanket alias.

## From F6
- tpm `Controller.probed` is never read.
- gic model still decodes interrupt-bank ranges with hex patterns instead of the map.

## From F2
- intel-eth MDIC: retry, register-offset and 82579-delay support so e1000e
  uses the shared transaction; igc statistics → `intel_eth::stats`.
- e1000e register-only helpers build a context from a private no-op `Hal`;
  they should take the register block directly.
- e1000e: 79 generation comparisons in PCH workarounds could become table
  columns.
- r8169 couldn't assert `Send` for `up`/`down` (needs the `Sync` test block).

## Flaky under load
- `hpet_clockevent` (x86) fails its 1 ms timing check under heavy host load
  (seen twice: 1.9 ms measured). Loosen the bound or measure in guest time
  only; same for any other wall-clock-sensitive scenario.

## From F3
- usb `Configuration` raw buffer default 512 B is too small for large UAC2
  devices; make the size caller-chosen.
- bt-hci async wrappers hold the transport while waiting; a sync "procedure"
  type for connection setup would let sends continue.
- audio model descriptors are hex literals; model host `reset_endpoint` isn't
  logged; QEMU "debounced in 0 looks" message is misleading.
- uas/ncm model files were reformatted after their last Kani run (fine; the
  gate re-proves on change).
- Unused workspace dependency warning `scsi-model` until P4 adopts it.
- Parallel QEMU runs collide on /tmp/boot-qemu/*.img; scripts should default
  to a per-run image dir (BOOT_QEMU_IMG_DIR works around it).
- USB API change list (old → new, Backpressure contract, halt rule):
  docs/cohesion-pass-4-usb-api.md.

## Landed in Phase 4 (hw agent) — adopt in Phase 5 where families didn't
- `hw::testing::{ZeroMmio, SendHal}` → replace local assert_send stubs.
- `wait::Paced` (awaited-probe waits; driver keeps the loop) → hda
  sync_power_state, sdhci ACMD41/CMD1/CMD13, ufs fDeviceInit, e1000e
  wait_autoneg, r8169 PHY waits, i8042 toggle_aux, ipmi transaction pacing.
- `wait::backoff` / `Bound::backoff` → delete subsys/pci/src/backoff.rs.
- `hw::pci::ConfigMmio` → pci `wait_lnksta` as `wait::bit`.
- `errors!` `#[cfg]` rows → virtio per-class wire modules can be gated.
- `probe::query::{find_read, count_reads, only_reads, fences}`, sim::trace re-exports.

## From Phase 4 net
- r8169 `Send` test for up/down: now unblocked by `hw::testing::ZeroMmio`.
- igb and e1000e could adopt igc's `intel_eth::stats` accumulator.
- igb gone-sweep stops at link up; extend over down/reset and the data path.
- r8169: RTL8127 RSS will need a shadow of rx buffer addresses for
  `reset_descriptors` (Linux rx_buf_dma_addr[]).
- Review lint `#[allow]`s in e1000e/tests/gone.rs and intel-eth mdic tests.

## From Phase 4 platform
- hw: `AmbaId::read_from` can't tell a gone cell from a non-PrimeCell (both None).
- hw/probe: a shared `run_within(future, virtual-time limit)` test helper; each
  platform crate's tests/audit.rs carries a copy.
- hpet: `Controller::new` reads HPET_ID before any wait, so an SB700 whose SMM
  emulation still answers all-ones at attach is Gone (documented).
- gic `send_sgi_self` has no barrier (documented).
- x2APIC MSRs and GICv3 system registers can't be gone-swept.
- hw::testing: a `Sync` zero `PciConfig` beside `ZeroMmio` (r8169 wrote a local
  `ZeroConfig`; any driver whose control futures borrow config space needs it).
- ipmi `exec`: per-step sleep lengths + one shared deadline don't fit `Paced`;
  consider a `Paced` variant with caller-supplied intervals.

## From Phase 4 storage+pci
- probe/sim: `Sim::run_within` hang guard (each crate copies a `within`);
  a removal plan that counts reads lost after removal with a shareable
  counter (pci wraps two register blocks); a `PciConfig` fault/trace adapter.
- hw: `DescRing` rebuild from saved indices (nvme `restore` replays through
  existing methods with a no-op barrier).
- pci: adopt `wait::backoff`/`ConfigMmio` (moving its Kani harness);
  `Device::enable`, `set_master`, `intx` don't check all-ones.
- Re-run aarch64 QEMU after final sdhci/ufs/pci edits (only x86 re-ran).

## From Phase 4 usb+bt
- probe: sync auditor's read rule resets at every doorbell regardless of which
  buffer it published; a per-buffer rule removes btusb's hand filtering.
- sim: a time-bounded `run` (now copied in usb_model::sweep, xhci and bt-hci
  gone.rs) — same request as `run_within` above.
- Move the three HID Kani harnesses in subsys/usb/src/proofs.rs to spec/hid.
- uas and ncm still take `&Configuration<I, E>` without the raw-size `R`.
