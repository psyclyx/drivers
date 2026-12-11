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
