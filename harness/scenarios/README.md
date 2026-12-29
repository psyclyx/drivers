# qemu-scenarios (`scenarios`)

The QEMU scenarios and everything they run on, shared by the two
bare-metal harnesses: `harness/boot-qemu` (aarch64 `virt`) and
`harness/boot-qemu-x86` (x86_64 `q35`). A boot crate is only the CPU
bring-up (vectors or IDT, MMU or page tables, the exit path); it builds a
`Ctx` and calls `scenarios::run_all(&mut ctx, scenarios::ALL)`.

Run them with `scripts/qemu-run.sh` and `scripts/qemu-run-x86.sh` (inside
`nix-shell -A shell` for x86, so `swtpm` is found).

## Layout

| File | Contents |
|------|----------|
| `src/<driver>.rs` | **one file per driver**, named after it: `nvme.rs`, `ahci.rs`, `gic.rs`, `i8042.rs`, ... |
| `src/basics.rs` | the harness itself: clock, DMA, the PCI table, raw NVMe/xHCI/platform registers, the exception self-test |
| `src/arp.rs` | the ARP exchange the NIC scenarios share |
| `src/concurrent.rs` | `concurrent_bring_up`: three controllers at once on `PollingQemuHal` |
| `src/lib.rs` | the `mod` list and `ALL`, the run order (one row per scenario) |
| `src/runner.rs` | `Scenario`, `fail!`/`skip!`/`ensure!`, `run_all` |
| `src/ctx.rs` | `Ctx` (what a scenario reaches) and the shared device ids |
| `src/bus.rs` | PCI bring-up through `halos-pci`, `bar`/`bar0`; on x86 `PortCfg` and `PCIEXBAR` |
| `src/hal.rs` | `QemuHal` (busy-wait) and `PollingQemuHal` (sleep = `hw::time::Deadline`), both logging to the console and counting `hw` events for `metrics.rs` |
| `src/metrics.rs` | the end-of-run summary `run_all` prints: per device, its waits (count, timed out, gone, failed) and its slowest wait against its bound, from `hw`'s events folded into one `probe::metrics::Counters`; lifecycle transitions and ignored failures; then per device its register (and port) reads and writes and its busiest registers, from `mmio.rs`'s tally. Observation only |
| `src/mmio.rs` | `Mapped`, the register block type every scenario hands its driver: a `VolatileMmio` in a `probe::Traced` recording into one run-wide `probe::Tally`, tagged with the driver's name (`bus::bar` picks it from the PCI id, `mmio::map(tag, ..)` names a platform block); on x86 `Ctx::ports_for(tag)` the same for port windows |
| `src/dma.rs`, `src/clock/`, `src/console.rs`, `src/board.rs`, `src/stack.rs` | DMA bump allocator, the two clocks, the two consoles (`halos-pl011`, `halos-uart8250`), the two memory maps, the stack guard |

A scenario that only one machine has (gic, arm-timer, pl011, pl031, the
virtio-mmio and PCI extras on virt; pit, hpet, apic, rtc-cmos, i8042,
uart8250, ipmi, tpm, i2c-i801 on q35) is gated on its `target_arch` as well
as its feature, in `lib.rs`. `bochs.rs` holds one scenario per machine.

## Adding or editing a scenario

1. Write `pub fn name(ctx: &mut Ctx) -> Result` in `src/<driver>.rs`. Find
   the device with `ctx.pci.find(PciId::new(vendor, device))`, give the
   driver `FunctionConfig::new(&ctx.cfg, func.bdf)` as its `PciConfig`, map
   BARs with `crate::bus::bar` (a counted `mmio::Mapped`; add the id to
   `bus::device_tag`), a fixed-address block with `crate::mmio::map(tag, ..)`,
   ports with `ctx.ports_for(tag)`, allocate DMA with `ctx.dma`.
2. Add the optional dependency and a `<driver> = ["dep:<driver>"]` feature
   to `Cargo.toml`, a forwarding `<driver> = ["scenarios/<driver>"]` to each
   boot crate that runs it, and the feature to `FEATURES` in
   `scripts/qemu-run*.sh`.
3. Add the `mod` line and one `scenario!(..)` row to `ALL` in `lib.rs`,
   behind the same `cfg`.

Driver scenarios keep their own `err`/`alloc` helpers; a scenario file
belongs to its driver's family. `concurrent.rs` drives nvme, ahci, virtio
and hda directly: a family that changes one of those APIs updates it too.

The crate is a root workspace member, so `cargo fmt --all` reaches it and
`scripts/check.sh` lints and builds its featureless core for both bare
targets. Lint the scenarios themselves from the root with the machine's
features (the list in `scripts/qemu-run*.sh`):

```
cargo clippy -p qemu-scenarios --target aarch64-unknown-none --features nvme,xhci,...,concurrent -- -D warnings
cargo clippy -p qemu-scenarios --target x86_64-unknown-none --features nvme,ahci,...,concurrent -- -D warnings
```

## The concurrent bring-up

`concurrent_bring_up` pins three driver control futures on the stack
(nvme + ahci + virtio-blk on virt, nvme + ahci + hda on q35), wraps them in
`hw::exec::Task` and polls them round-robin from one loop that also does
unrelated work. Every bring-up logs its milestones; the scenario checks all
three finish, at least one device's milestones are split by another's (two
bring-ups interleaved), and the loop had passes to itself while a bring-up
was still waiting. It does not depend on which device is fast: QEMU's NVMe
and virtio-blk can finish inside their first poll.
A typical aarch64 run (`n` nvme, `a` ahci, `v` virtio-blk):

```
  784331 passes in 306.886672ms, 784327 with no driver progress
  order: nnnaaavvvvvnnnaa
```

AHCI's COMRESET debounce is the long wait; the loop does its own work
through it instead of spinning in `block_on`.

## Stack

Both boot crates have a 1 MiB stack, painted at boot. `run_all` fails a
scenario that reaches its lowest 4 KiB (an overflow corrupts `.bss`,
`.data` and `.rodata` just below, which shows up as nonsense in unrelated
later scenarios) and prints the high-water mark at the end: about 280 KiB
on virt (the USB scenarios), 72 KiB on q35.
