# Wave 6

Branch `wave-6` (from `main` at 2a2e4c7). Seven authors work concurrently,
each on a disjoint set of crates. The standing instructions are
`docs/agent-brief.md`; this file adds what is specific to the wave.

| Lane | Crates (new unless noted) | Test |
|---|---|---|
| A | `drivers/iommu/smmu-v3` (+ model) | Q aarch64 `-M virt,iommu=smmuv3` |
| B | `drivers/iommu/intel-iommu` (VT-d DMA remapping; + model) | Q q35 `-device intel-iommu` |
| C | `drivers/storage/megaraid-sas` (+ model) | Q x86 `-device megasas-gen2` |
| D | `drivers/net/ixgbe` (+ model), on `intel-eth` | M |
| E | `drivers/platform/intel-lpss`, `drivers/spi/intel-spi` (+ models) | M |
| F | `drivers/misc/mei` (+ model) | M |
| G | Cohesion follow-ups: `docs/cohesion-pass-4-inbox.md` | existing |

## Shared rules for this wave

- New class directories (`iommu`, `platform`, `spi`, `misc`) are fine;
  keep the layout `drivers/<class>/<dev>/` + `model/`.
- IOMMUs (lanes A and B) are drivers like any other: nothing else in the
  workspace depends on them, and they do not change `hw::DmaBuffer`. The
  embedder composes them (it maps a buffer, then hands the device the IOVA).
  Both should converge on one shape so a later pass can lift a
  `subsys/iommu` trait without rewriting either:
  - a `Controller` (bring-up, global config, fault/event reporting through
    `take_irq`/`on_irq`-style plain data),
  - a command/invalidation queue value with sync `submit`/`poll` and a thin
    `async` wrapper (`CMDQ` + `CMD_SYNC`; VT-d queued invalidation +
    wait descriptor),
  - a `Domain`-like value owning one translation table in caller-provided
    `DmaBuffer` pages (`map(iova, pa, len, perms)` / `unmap` returning what
    must be invalidated; no allocator inside: the caller supplies page
    tables through a small trait or a fixed pool const generic),
  - stream/device attach (STE / context entry) as its own method.
  Do not create `subsys/iommu` in this wave; record the common shape you
  ended up with in your README under "Toward a shared IOMMU trait".
- QEMU: enabling an IOMMU on the shared machine affects every other
  scenario's DMA. Both QEMU models start with translation disabled (pass
  through), so adding the device is safe; your scenario must leave every
  other device working: translate only the device under test (bypass or
  identity for the rest), and disable translation again when it finishes,
  or run in a separate QEMU invocation in the run script if that is
  cleaner. Say which in your report. `intel-iommu` needs
  `intremap=off` without a split irqchip.
- Shared files (root `Cargo.toml`, root `README.md`, `docs/roadmap.md`,
  `harness/scenarios/{Cargo.toml,src/lib.rs,src/concurrent.rs}`, the boot
  crates' `Cargo.toml`, `scripts/qemu-run*.sh`): re-read immediately before
  each edit, one-line additions, never reorder or reformat. Lane G owns
  `base/` edits; other lanes needing an `hw`/`probe`/`sim` addition make it
  small, additive and tested, and list it (check
  `git -c core.fsmonitor=false diff base/` first).
- Do not commit. Mark your roadmap row ▶ when you start and ✓ when green.
