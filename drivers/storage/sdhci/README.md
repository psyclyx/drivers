# pure-sdhci

A pure, verified, `no_std` SD Host Controller (SDHCI) driver with the SD
memory card and eMMC card protocol: the hardware knowledge of Linux's
`sdhci` host driver and the MMC core, without the kernel. `#![no_std]`,
`#![forbid(unsafe_code)]`, no dependencies beyond `pure-hw`, no allocation,
no locks; one `Controller<M: Mmio, D: DmaBuffer>` per slot and an
`IrqHandle<M>` for its interrupt context.

## Scope

* **Host controller** (spec 1.00 to 4.20): attach from the capabilities
  (DMA engine choice, clocks, voltages, host capabilities, request
  geometry: the pure half of `sdhci_setup_host`), software reset, init with
  v4 mode, interrupt enables, card detection, clock divider arithmetic for
  v2 / v3 / programmable clocks with presets, power, `set_ios` in Linux's
  order, the signal-voltage switch, tuning (`sdhci_execute_tuning`), the
  HS400 tuning preparation.
* **Request path**: SDMA (with boundary restarts) and ADMA2 (32-bit,
  64-bit v3 and v4 layouts, 64 KiB chunking, the zero-length and
  end-attribute quirks), manual CMD23, Auto CMD12 / Auto CMD23 / v4 auto
  select, busy (R1b) completion, the software timeout, and Linux's recovery
  (`CLOCK_BEFORE_RESET`, CMD/DAT resets, the owed CMD12,
  `RESET_AFTER_REQUEST`). PIO payload is the caller's (codecs provided).
* **Card protocol** (`card`): SD bring-up (CMD0/CMD8/ACMD41 with CCS/XPC,
  CID, RCA, CSD v1/v2/v3, select, SCR, SD Status, CMD6 switch caps, high
  speed, 4-bit bus, write protect); eMMC bring-up (CMD1 with HCS, CID, RCA,
  CSD, select, EXT_CSD, user partition, power-off notification, HS, 8/4-bit
  with the EXT_CSD comparison, HPI, cache); block reads and writes
  (CMD17/18/24/25, CMD23 or CMD12), the post-write busy wait, cache flush,
  power off.
* **Quirks**: `sdhci-pci-core.c`'s id table, subdevice and class rows and
  probe-time adjustments as data (`board_for` on a `hw::pci::PciKey`,
  `board_for_id`), every
  `SDHCI_QUIRK*`/`SDHCI_QUIRK2*` bit Linux defines.

### Linux files covered

| Linux | Here |
|-------|------|
| `drivers/mmc/host/sdhci.c`, `sdhci.h` | `regs`, `ctrl`, `io`, `clock`, `wire::adma`, `wire::cmd` |
| `drivers/mmc/host/sdhci-pci-core.c`, `sdhci-pci.h` (+ `sdhci-pci-gli.c`, `-o2micro.c`, `-arasan.c`, `-dwc-mshc.c` rows) | `quirks`, `Config::for_pci`, `Config::slot_info` |
| `drivers/mmc/core/core.c` (`mmc_power_up/off`, `mmc_set_*`, `mmc_select_voltage`, `mmc_set_data_timeout`, `mmc_init_erase`) | `card::ops`, `card::Card::init_erase`, `clock::data_timeout` |
| `drivers/mmc/core/sd.c`, `sd_ops.c` | `card::sd`, `wire::{cid,csd,scr,ocr}` |
| `drivers/mmc/core/mmc.c`, `mmc_ops.c` | `card::mmc`, `wire::ext_csd` |
| `drivers/mmc/core/block.c` (`mmc_blk_rw_rq_prep`, `card_busy_detect`) | `card::io` |
| `include/linux/mmc/{mmc,sd,core,card,host}.h` | `wire`, `ios`, `quirks::HostCaps` |

## Layout and ownership

| Module | Contents |
|--------|----------|
| `regs` | the `hw::regs!` map `SDHCI` (names for tracing, `unordered` interrupt registers), `bitfield!` types, PCI config bits |
| `wire` | commands/responses, ADMA2 descriptors, CID/CSD/SCR/SD Status/CMD6 status/EXT_CSD, OCR; usable alone |
| `ctrl` | `Config` (`Timeouts`, `Retries`), `Controller::new`, `State` (`hw::staged!`), reset/init, clock, power, `set_ios`, voltage switch, tuning, card detection |
| `io` | sync `issue`; the interrupt split `IrqHandle::take_irq` (read + ack, interrupt context) / `Controller::on_irq` (apply); `poll` = both; async `request` with recovery |
| `clock` | pure clock, timeout and deadline arithmetic |
| `card` | `ops` (command helpers, polls, power), `sd`, `mmc`, `io` (block request shape, busy wait) |
| `quirks` | board table, quirk flag sets, host capability flags |

The caller owns: the `Controller` (register handle, `HostInfo`, `Ios`, the
ADMA table it lent, the one request in flight), each `card::Card` (plain
`Copy` data), a 512-byte scratch `DmaBuffer` lent to the register reads,
and all payload memory as `Segment`s. The SD bus is serial, so the slot is
one `&mut` value; the caller picks the lock or the owning task. The
interrupt context holds only an `IrqHandle` (a clone of the register
handle): `take_irq` acknowledges `INT_STATUS` with or without a request in
flight (so a card-detect interrupt never stays asserted), takes no `hal`
and cannot log; the slot's owner applies the returned `Irq` with
`on_irq`. `into_buffer` hands the ADMA table back at teardown.

## Verification

Tiers per `ARCHITECTURE.md`. T0 (forbid unsafe, pedantic clippy clean,
wasm32 and `x86_64-unknown-none` builds) holds for the whole crate.

| Component | Tier | Evidence |
|-----------|------|----------|
| `wire::cid` (`unstuff_bits`, CID) | T3 | proptest stuff/unstuff; Kani `unstuff_stuff_roundtrip` (every field position) |
| `wire::csd` | T3 | proptest v1/v2/MMC against an independent packer; Kani `csd_decoders_total` |
| `wire::cmd` (command register, 136-bit unshift, R1) | T3 | proptest; Kani `response_136_roundtrip`, `command_and_block_size_encoding`, `card_busy_decision` |
| `wire::adma` | T3 | proptest table vs a model; Kani `adma_desc_roundtrip` (3 layouts), `adma_descs_for` |
| `wire::scr` (SCR, SD Status, CMD6) | T3 | proptest validity, AU table, switch indexing; Kani `switch_arguments`, `switch_status_in_bounds` |
| `wire::ext_csd` | T1 | decode total over random 512-byte images (proptest), unit test against a 5.1 sample; `switch_arg` in Kani `switch_arguments` |
| `wire::ocr` | T3 | proptest; Kani `select_voltage`, `vdd_mapping` |
| `clock` | T3 | unit tests, proptest; Kani `calc_clk_v2_never_overclocks`, `calc_clk_v3_never_overclocks` (card clocks >= 10 MHz), `calc_timeout_covers_target`, `data_timeout_bounds` |
| `card::io::rw_shape`, `card::ops` pure parts | T3 | proptest vs a model; Kani `rw_shape_properties` |
| `quirks` | T1 | table lookups, class and subdevice rows, revision fixups, the vendor-interface abort (unit tests) |
| `regs` (`hw::regs!` map) | T1 | unit test: names, the `RESPONSE` array, `unordered` interrupt registers |
| `ctrl`, `io`, `card` | T2 | 56 scenario tests against `pure-sdhci-model` (below), including the `probe` fence and sync audits and a surprise removal at every register access of SD and eMMC bring-up; Miri clean on the 37 unit and 15 bring-up tests (the fault and I/O suites exceed a 15-minute Miri budget; no UB seen in the part that ran) |
| whole stack | T2+ | `sdhci_wasm_demo` under wasmtime; QEMU `sdhci-pci` + `sd-card` on bare-metal x86_64 (`boot-qemu-x86`, `sdhci_sd_roundtrip`) |

Scenario tests (`tests/`): `bringup` 18 (the JMicron revision-0 ADMA check resolved at attach, control futures `Send` with their sizes, attach writes nothing, RESET_ALL
before interrupt enables, SDHC HS 4-bit with the identification clock at
<= 400 kHz, v1.x SDSC byte addressed at default speed, QEMU's v2 caps, v4
mode with 64-bit v4 ADMA, eMMC HS 8-bit with cache/HPI/power-off
notification, 8-bit fallback to 4 when the slot wires 4 lines, boot
partition switched back to user, byte-addressed eMMC, SD attach failing on
eMMC then MMC attach, write protect, power cycle and re-attach); `io` 13
(Auto CMD23 round trips, ADMA scatter order, SDMA boundary restarts, CMD12
for a v1 card, eMMC round trip, the sync `issue`/`poll` path by hand, the
interrupt line, rejection before the bus, `card_busy_detect` polling,
stuck programming, the interrupt handle acknowledging a card-detect interrupt with no request in flight, driving a request beside the controller, and reporting a vanished controller); `faults` 15 (CMD CRC retried, persistent CMD timeout,
data CRC with CMD+DAT reset and recovery, the owed CMD12 after a data
timeout, ADMA error status, lost interrupt → software timeout → recovery,
hung reset, unstable clock, no card, removal mid-request with the card
event, vanished controller before and after attach, CMD6 switch error,
eMMC without HS, op-cond never ready); `audit` 10 (below); `prop` 13. Unit
tests: 38. Model: 2.

### Audits and surprise removal (cohesion pass 4, phase 4)

`tests/audit.rs` runs `probe::audit::fences` and `probe::audit::sync`
against the `SDHCI` map over host bring-up, SD attach and ADMA2 and SDMA
round trips (and a manual-CMD23 ADMA round trip), and wraps the register
block in `probe::Faulty` with `probe::fault::Removal::after(k)` for
every `k` over `add_host` + card attach + one block read, SD (about 430
accesses) and eMMC; each run must end in `Error::Gone`, or `Ok` only when
no read was answered by the vanished device, within 600 s of virtual time
(`sim::Sim::run_within`) under Linux's own bounds. What they found, each
fixed with a regression test in the same file:

* **Unfenced ADMA table** (fences). The descriptor table (and the
  caller's payload) was published by a `Fence::DmaWrite` just before
  `COMMAND`, but `TIMEOUT_CONTROL`, `HOST_CONTROL`, `ADMA_ADDRESS` and the
  block registers were written after the table with no fence between.
  Linux's `writel()` carries the barrier on each of those stores. Now
  `issue` writes the table before any register access and fences once,
  then programs the registers.
* **Stale ADMA table with a manual CMD23** (found while fixing the
  above). With Auto CMD23 unavailable (`ACMD23_BROKEN`, or a v2 host) the
  main command was sent after CMD23 through a path that set
  `ADMA_ADDRESS` but never wrote the table, so the controller walked
  whatever the previous request had left (Linux's `sdhci_send_command()`
  for the main command runs `sdhci_prepare_data()`, which builds it).
  Fixed by the same change; `manual_cmd23_with_adma_builds_the_table`.
* **Voltage switch on a vanished controller** (removal) returned
  `Device(VoltageSwitchFailed)`: its `HOST_CONTROL2` read-back was all
  ones. Now `Gone`.
* **All-ones response decoded as card data** (removal). A controller
  vanishing between a command's interrupt and the response read completed
  the command `Ok` with all-ones response words, which SD attach decoded
  as a CSD (`BadRegister(Csd)`). A response word of all ones now makes the
  completion check `INT_STATUS`; all ones there is `Gone` (Linux
  `sdhci_irq()`'s `intmask == 0xffffffff`). No cost on the normal path.
* **Extra MMIO read per data completion** (removal). `on_irq` read
  `COMMAND` on every data interrupt; Linux reads it only on a CRC error
  (`sdhci_data_irq()`'s `&&`). Now lazy.
* `resend_main` (the command after a manual CMD23) now checks
  `PRESENT_STATE` for all ones like `send_command` does.

The ACMD41/CMD1, CMD13 and DAT0 polls already returned `Gone` (each
command's `take_irq` sees `INT_STATUS` all ones). They now run under
`hw::wait::Paced` (CMD13/DAT0 with `Bound::backoff`, 32 µs doubling to
32 ms as `__mmc_poll_for_busy`), so each reports one `Event::Waited`
(`bringup.rs` `op_cond_poll_reports_a_wait_event`); they were hand-written
loops that reported none.

* Kani: `scripts/kani.sh -p pure-sdhci` → 17 harnesses, 17 verified, 0 failures.
* T4 (register-trace equivalence with Linux) is not claimed; the scenario
  tests assert Linux's ordering where it matters (reset before enables,
  identification clock first, `ARGUMENT2` carrying the Auto CMD23 count).

### The model (`pure-sdhci-model`)

A byte-lane register file (narrow writes touch only their lanes, so
`COMMAND`'s write fires the command and the W1C status is per lane), the
inhibit bits until the next tick, SDMA with boundary pauses, an ADMA2
walker (decoding descriptors with this crate's `wire::adma`), Auto
CMD12/23, status-enable gating and the interrupt line, bus-width agreement
between host, card and slot wiring. Cards: SDSC v1, SDHC, eMMC with their
command state machines and register images packed by the model's own bit
writer and CRC7. Faults: `inject` (CMD timeout/CRC, data timeout/CRC, ADMA
error, lost interrupt), hung reset, unstable clock, card removal/insertion,
`vanish`.

## Performance

Numbers predate cohesion pass 4 (not re-run; the data path since gained
nothing but the lazy `COMMAND` read, which removes an MMIO access).
`cargo bench -p pure-sdhci --bench datapath` (criterion, `NopHal` over an
`ArrayMmio` with `INT_STATUS` write-1-to-clear, `HostDma`; x86_64, release):

| Benchmark | Time |
|-----------|------|
| `rw_request` (build a block request: opcode, address unit, CMD23 decision, data timeout) | 2.7 ns |
| `issue_poll/read_8` (8-sector ADMA2 read: issue with table, registers, fence, `COMMAND`; then `poll` acks, reads the response, completes) | 68 ns |
| `issue_poll/read_128_sg16` (64 KiB over 16 segments) | 154 ns |
| `adma_build/64` (64 descriptors, 64-bit v3 layout) | 405 ns (6.3 ns/descriptor) |

## Integrating

See the crate docs' "Wiring it into a kernel" for the sequence. In short:
`Config::for_pci(PciKey::read_from(&pci))`, enable bus mastering,
`Controller::new(regs, Some(adma_table), cfg)`, `add_host`, then `card::sd::attach` (falling back
to `card::mmc::attach`) with a 512-byte scratch buffer. The data path is
`card::io::rw_request` + `Controller::issue` from the submitter and
`IrqHandle::take_irq` in the interrupt handler and `Controller::on_irq`
in the slot's owner (or `Controller::poll` from a poll loop), with
`card::io::busy_detect` after writes; `card::io::read`/`write` do all of it
on the control path. `harness/scenarios/src/sdhci.rs` is a
complete polled integration.

## Known gaps

* **UHS-I and HS200/HS400 are not driven by the card layer.** The host
  primitives exist (`start_signal_voltage_switch`, `execute_tuning`,
  `prepare_hs400_tuning`, UHS timings in `set_ios`), but `card::sd` never
  requests S18R (so cards stay at 3.3 V, SDR25 at most) and `card::mmc`
  stops at HS 52 MHz SDR (no DDR52, HS200, HS400, HS400ES).
* **Erase / trim / discard** are not implemented in `card` (the timeouts,
  `erase_size`/`pref_erase` and `EXT_CSD` fields are there).
  `ERASE_GROUP_DEF` is never set.
* No SDIO, no SD UC (SDUC is decoded, not driven), no RPMB / boot partition
  access, no command queueing (CQE), no UHS-II.
* PIO data transfers are the caller's; the request state machine is DMA
  only (`Unsupported::NoDma` without an engine).
* Retuning (`retune_needed`) is reported, not acted on.
* The eMMC bus-width fallback leaves the last width tried in force when
  every width fails, as Linux does.
* Linux's per-vendor host ops (`sdhci-pci-gli.c` PLL programming,
  O2Micro, Intel DSM calls, AMD's reset wait beyond what `quirks` encodes)
  are mostly table data here, not the vendor register sequences.
* T4 not claimed; QEMU coverage is an SDSC card on a v2.00 controller
  (QEMU's `sdhci-pci` default); the v3/v4, SDHC and eMMC paths are covered
  by the model only. `boot-qemu` (aarch64) has no SDHCI scenario.

## Shape (cohesion pass 4)

* `Controller<M: Mmio, D: DmaBuffer>`; every method asks only for what it
  uses: `issue`/`on_irq`/`poll` take `Clock + Barrier`, the waits
  `Sleep + Diag`, anything that runs a request `Hal` (`Sleep + Barrier +
  Diag`).
* `IrqHandle<M>` (`Controller::irq_handle`, `M: Clone`) with `take_irq`
  for interrupt context; `Controller::on_irq` applies the `Irq`. Card
  detect is `Irq::card_changed`; over-current, re-tune and unexpected bits
  are `Irq` methods, not log lines.
* Errors are `hw::Error` over an `hw::errors!` vocabulary: what the
  controller or card reported is `Error::Device(Fault::..)`
  (`NoCard`, `Command`, `Data`, `CardStatus`, ...); a departed controller
  is `Error::Gone`.
* `Timeouts` fields are `hw::Bound`s (limit + poll) or fixed `Duration`s;
  retry counts and loop bounds are `Config.retries: Retries`
  (`MMC_CMD_RETRIES`, `MAX_TUNING_LOOP`, `sdhci_irq`'s 16 rounds).
* `State` (`New`/`Up`/`Removed`/`Gone`) is `hw::staged!`; transitions are
  `hw::lifecycle` events. Waits are `hw::wait::{until, bit}` with `Wait`
  labels; results Linux ignores go through `hw::ignore`.
* Quirks are never changed after attach: the JMicron revision-0 ADMA check
  (`jmicron_probe_slot`, which needs the vendor version register) is
  resolved in `Controller::new` into `HostInfo::use_adma` from
  `Config.pci.revision`.
* `Config::for_pci(PciKey) -> Option<Config>`: `None` both when no row
  binds and for a vendor-specific programming interface (Linux returns
  `-ENODEV` for both).
* Control-future sizes (`size_of_val`, x86_64 debug, from
  `tests/bringup.rs`): `add_host` 400 B, `card::sd::attach` 1712 B,
  `card::mmc::attach` 2248 B, `card::io::write` 1656 B. They are `Send`
  when `M: Sync` (a future holds `&M` across its sleeps) and `D: Send`.
