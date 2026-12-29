# halos-i2c-designware

A pure, verified, `no_std` driver for the Synopsys DesignWare `DW_apb_i2c`
controller as an I2C master: the hardware knowledge of Linux's
`i2c-designware` driver without the kernel. `#![no_std]`,
`#![forbid(unsafe_code)]`, no allocation, no locks, no dependencies beyond
`halos-hw` and the shared I2C core `halos-i2c`. One `Controller<M: Mmio>` per
controller; it implements `i2c::I2c`, so every `halos-i2c` client runs
on it directly and every SMBus client through `i2c::Emulated`.

> **Model-only.** QEMU has no DesignWare I2C controller on `q35` (or any
> x86 machine), so there is no `boot-qemu` scenario. Everything here is
> verified against `halos-i2c-designware-model`, a databook-derived model,
> and nothing has run on silicon.

## Scope

* **Attach** (`Controller::new`, reads only): `IC_COMP_TYPE` with the
  all-ones and access-mode checks (`i2c_dw_init_regmap`: native, byte-swapped
  or 16-bit; the latter two are `access::Swab`/`access::Word16` wrappers
  the caller picks after `Unsupported::ByteSwapped`/`WordAccess`), the SDA
  hold decision (`i2c_dw_set_sda_hold`), the FIFO depths
  (`i2c_dw_set_fifo_size`, Wangxun's fixed 4/1), the SCL counts and speed
  (`i2c_dw_set_timings_master`, including the high-speed fallback and the
  register read-back when there is no clock), `IC_CON`'s firmware
  `BUS_CLEAR_CTRL` (`i2c_dw_probe_master`), the functionality mask
  (`i2c_dw_configure_master`, `i2c_dw_func`).
* **Init / handoff / stop**: `i2c_dw_init` in Linux's order (disable, SMBus
  interrupt mask, six SCL count registers, SDA hold, `TX_TL`, `RX_TL`,
  `IC_CON`, interrupt mask), `__i2c_dw_disable` with the abort of a held
  bus (enable for ten signalling periods if needed, `IC_ENABLE.ABORT`,
  bounded wait, then the disable loop on `IC_ENABLE_STATUS`), `i2c_dw_disable`.
* **Transfers**: `i2c_dw_xfer_common` (split at `I2C_M_STOP`,
  `i2c_dw_msg_is_valid`, `I2C_AQ_NO_ZERO_LEN`), `__i2c_dw_xfer_one_part`
  (bus-idle wait, `i2c_dw_xfer_init` with 10-bit `IC_CON`/`IC_TAR`, the Bay
  Trail dummy read), and the interrupt body as a sync step
  (`i2c_dw_isr_master`, `i2c_dw_read_clear_intrbits`,
  `i2c_dw_process_transfer`, `i2c_dw_xfer_msg` with STOP/RESTART bits and
  the TX/RX room limits, `i2c_dw_read`, `i2c_dw_recv_len` for SMBus block
  reads with and without PEC, the `IC_RX_TL` sizing), the controller-active
  check after STOP, the abort decode (`i2c_dw_handle_tx_abort`), and
  `__i2c_transfer`'s retries on arbitration loss within the adapter timeout.
* **Recovery**: re-init after a transfer timeout or a master stuck active
  (Linux's `i2c_recover_bus` + `i2c_dw_init`; the GPIO half is the
  caller's), the controller's SDA-stuck bus clear when the firmware enabled
  `BUS_CLEAR_CTRL`, `Controller::recover` for after the caller's GPIO
  recovery.
* **Tables**: `i2c_designware_pci_ids[]` with each row's `dw_scl_sda_cfg`,
  clock and `setup` effects (Medfield 0x0817 standard mode, Navi polling +
  standard mode), `dev->flags` as `hw::flags!` with Linux's bit numbers,
  `Config::with_acpi` for `SSCN`/`FMCN`/`FPCN`/`HSCN`,
  `timing::adjust_bus_speed` for the firmware bus speed.
* **Platform controllers** (`dw_i2c_plat_probe`): `Config::for_platform(clk_khz,
  &FwTimings)` takes the input clock and the `i2c_parse_fw_timings`
  properties (`clock-frequency`, `i2c-sda-hold-time-ns` converted with the
  clock, the SDA/SCL fall times) as plain data, and `with_flags` the match
  data's `dev->flags`.
* **Intel LPSS functions** are not this crate's, as in Linux:
  `intel-lpss-pci` binds the PCI function, releases it from reset, remaps
  it and creates the `i2c_designware` cell with a clock and a software
  node; `i2c-designware-platdrv` binds the cell. Here that is
  `halos-intel-lpss` (id table, reset/remap, `clock_rate()`,
  `Props::I2c`) composed by the caller into `Config::for_platform`;
  `Config::for_pci` returns `None` for an LPSS id. `halos-intel-lpss`'s
  `tests/compose.rs` checks the composition for all 190 LPSS I2C rows.

### Linux files covered

| Linux | Here |
|-------|------|
| `include/linux/designware_i2c.h`, `i2c-designware-core.h` | `regs`, `quirks::Flags`, `xfer` status bits |
| `drivers/i2c/busses/i2c-designware-common.c` | `ctrl` (`new`, `init`, `disable`, bus-idle wait), `timing` (counts, SDA hold, FIFO, speeds), `abort` |
| `drivers/i2c/busses/i2c-designware-master.c` | `timing::set_timings_master`, `xfer` (the ISR path), `ctrl` (`begin`/`end`/`transfer`, recovery) |
| `drivers/i2c/busses/i2c-designware-pcidrv.c` | `quirks` pcidrv rows, `Config::for_board` |
| `drivers/i2c/busses/i2c-designware-platdrv.c` | `Config::for_platform` (clock, SDA hold ns conversion), `FwTimings`, `Config::with_flags`, `Config::new`, `ACCESS_POLLING` |
| `drivers/i2c/i2c-core-base.c` (`i2c_parse_fw_timings`) | `FwTimings` (the fields this driver uses) |
| `drivers/i2c/i2c-core-base.c` (`__i2c_transfer` retries, `adapter.timeout`) | `I2c::transfer`, `Timeouts::transfer` |

## Layout and ownership

| Module | Contents |
|--------|----------|
| `regs` | `DW_IC_*` offsets and `bitfield!` types, abort bits |
| `timing` | pure: `scl_hcnt`/`scl_lcnt`, `set_timings_master`, `master_cfg`, speeds, `sda_hold`, `fifo_depths`, `queue_budget`, `rx_threshold`, `recv_len` |
| `abort` | pure: `AbortSource`, `Cause` with Linux's strings and the `ErrorKind` class (no errno) |
| `quirks` | `Flags`, `Board`, `Chip`, the pcidrv id table, `board_for` |
| `xfer` | `Transfer` (the per-transfer state) and the sync service/ISR step |
| `ctrl` | `Config` (`for_pci(PciKey)`, `for_platform(clk_khz, &FwTimings)`), `FwTimings`, `Timeouts` (`Bound`s), `Controller`, `IrqHandle`, `impl Adapter + I2c` |
| `access` | `Swab`, `Word16` register access wrappers |
| `error` | the `hw::errors!` table: `Wait`, `Invalid`, `Unsupported`, `Fault` (`Abort(AbortSource)`, `SpuriousStop`, `Incomplete`, `BlockOverflow`, `BusStuck`); `impl i2c::FaultKind` |

The caller owns the `Controller` (register handle, `Config`, the attach
results, the `Transfer` in flight) and the messages; nothing is
allocated and there is no DMA. One transfer at a time, `&mut self`
throughout: the bus lock is the caller's `&mut`.

## Verification

Tiers per `ARCHITECTURE.md`. T0 (forbid unsafe, pedantic clippy clean,
`wasm32-unknown-unknown` and `x86_64-unknown-none` builds) holds for the
whole crate.

| Component | Tier | Evidence |
|-----------|------|----------|
| `timing::scl_hcnt`/`scl_lcnt` | T3 | proptest vs a 128-bit reference (full widths) and "covers the period within half a cycle"; Kani `scl_counts_round_to_nearest` (the counts, any clock and times) and `cycles_round_to_nearest` (the rounding, for clocks to 1 GHz over 32 µs) |
| `timing::set_timings_master` | T3 | unit tests against hand-computed Linux values (100/25/133 MHz, FS+, HS, fallback, presets); Kani `timings_without_clock` (every preset/register/param combination) |
| `timing` speeds, `master_cfg`, `sda_hold`, `fifo_depths` | T3 | proptests; Kani `master_cfg_bits`, `bus_speed_rounding`, `sda_hold_rules`, `fifo_depths_bounded` |
| `timing::queue_budget`, `rx_threshold`, `recv_len` (the FIFO arithmetic of the ISR) | T3 | proptest of `queue_budget` against a literal transcription of Linux's inner loop; Kani `queue_budget_never_overflows`, `rx_threshold_fits`, `recv_len_total` |
| `abort` | T3 | proptest of the classification order; Kani `abort_classification`, `abort_cause_bits_roundtrip` |
| `quirks` | T1 | table lookups, no duplicate ids, pcidrv row count (38), LPSS ids unbound; `for_platform` from clock and properties (the 190 LPSS I2C rows composed through `halos-intel-lpss` in its `tests/compose.rs`) |
| `xfer`, `ctrl` | T2 | 35 scenario tests and 2 audit tests (fences, syncs, a `Removal` sweep) against the model, 2 property tests (below) |
| whole stack | T2 | `designware_wasm_demo` builds for `wasm32-wasip1` and runs under wasmtime |

Tests: 18 unit tests (`src/`), and in `tests/`:
`bringup` 11 (attach writes nothing; `init`'s register order and values
against Linux's formulas for a Broxton-class LPSS function's platform
configuration; Baytrail's
table counts in standard mode; register read-back without a clock; ACPI
`FMCN` override; high-speed fallback and HS counts; bad speed and the
three access-mode refusals; vanish before and after attach; the firmware
handoff of a held bus through `IC_ENABLE.ABORT`; board rows from
configuration space (an LPSS id does not bind) and Navi's refusal;
`for_platform` from a clock and firmware timings, the speed and flags; `ACCESS_POLLING` keeping
`IC_INTR_MASK` at 0), `xfer` 13 (EEPROM write/read and the exact command
stream; 255-byte transfers through 8-deep FIFOs; 2-deep FIFOs; SMBus
byte/word/I2C-block/receive-byte through `Emulated`; SMBus block read with
`RECV_LEN` (5 and 32 bytes, through an 8-deep FIFO), with PEC; Linux's
invalid-count substitution and the overflow report; 10-bit addressing and
the return to 7-bit; `I2C_M_STOP` splits; consecutive writes with RESTART
and their refusal without `emptyfifo_hold_master`; message checks before
the bus; the interrupt-driven `begin` + `IrqHandle::take_irq` + `on_irq` + `end` API, the line silenced between the two halves; `ACCESS_INTR_MASK`),
`faults` 12 (absent target, injected address and data NAKs with
`TX_FLUSH_CNT`, arbitration loss retried and exhausted, SDA stuck without
and with `BUS_CLEAR_CTRL` (recoverable and not), a hung target through the
adapter timeout, GPIO recovery and `recover`, clock stretching under and
over the timeout, a busy bus, a master stuck active after STOP, vanish
between and during transfers, stop/restart), `audit` 2 (fence and sync
audits clean over init, transfers and `disable` (no DMA: trivially, kept
as the regression), and surprise removal at every one of the 2773
register accesses (`probe::fault::Removal` under `Sim::run_within`) of probe, `init`, transfers
through small FIFOs, the bus clear, `BusStuck`, `recover`, a hung target
through the abort-and-disable kill path and `disable` (data checked
against the EEPROM): always `Gone` (or `Ok` having lost no read); the
`Removal` sweep found nothing new, the earlier `GoneAfter` sweep found
`disable` returning `Ok` when the controller left during it, now `Gone`
when `IC_CLR_INTR` reads all ones), `prop` 2 (random lists of
write, write-read and read transactions to 7-bit, 10-bit and absent
targets through random FIFO depths 2..=16, compared with the same messages
on an ideal controller (`TargetBus::execute`): same result class, same
bytes, same EEPROM contents, same bus event sequence, no FIFO
overflow/underflow; 96 cases; and every random failure is a NOACK with the
interrupt line quiet afterwards), `send` 1 (`init` and `transfer` futures
are `Send`; `IrqHandle` is `Send + Sync`). Model unit tests: 2. **60
tests** in all.

* Kani: `scripts/kani.sh -p halos-i2c-designware` → **12 harnesses, 12
  verified, 0 failures**.
* Miri (before cohesion pass 4, not re-run): all 56 driver tests (unit, `bringup`, `xfer`, `faults`, `prop`) pass
  under `PROPTEST_CASES=8 MIRIFLAGS=-Zmiri-disable-isolation miri test -p
  halos-i2c-designware` (about 3 minutes).
* T4 (register-trace equivalence with Linux) is not claimed; the bring-up
  test asserts `i2c_dw_init`'s write order and values.

### The model (`halos-i2c-designware-model`)

Written from the databook, decoding with this crate's `regs` only:
configurable FIFO depths, `IC_COMP_*`, `IC_CON`/`IC_TAR`/counts writable
only while disabled (ignored writes counted), the master state machine
executing the TX FIFO on a `i2c_model::TargetBus` one bus action per
byte time (from the programmed counts and the input clock): START with the
first command's direction, repeated START on `RESTART` or a direction
change, STOP on `STOP`, hold (`MST_ON_HOLD`) on an empty FIFO, `TX_ABRT`
with the source bits and `TX_FLUSH_CNT`, the TX FIFO held flushed until
`IC_CLR_TX_ABRT`, level `RX_FULL`/`TX_EMPTY` against the thresholds,
latched bits cleared by their `IC_CLR_*`, a controller that cannot be
disabled while holding the bus, `ABORT`, SDA-stuck recovery. Faults: NAK
address/data, arbitration loss `n` times, SDA stuck (recoverable or not),
clock stretching, a hung target (released by `release_scl`), master
active after STOP, busy bus, `vanish`. The bus is public (`bus`,
`bus_mut`, `with`), so an I2C-HID device model or any `Target` can sit
behind the controller.

## Performance

`cargo bench -p halos-i2c-designware`, release profile, x86_64, this
machine (shared with other agents' Kani runs during measurement, so
expect a few percent of noise), criterion point estimates, measured before
cohesion pass 4 and not re-run since:

| `datapath` | time |
|---|---|
| `service_fill_tx_64` (TX_EMPTY: queue 64 write commands) | 18.0 ns |
| `service_drain_rx_64` (RX_FULL: 64 bytes into the buffer, then TX_EMPTY with a full RX FIFO) | 54.3 ns |
| `service_idle` (nothing pending: one status read) | 3.3 ns |
| `abort_kind` | 1.2 ns |
| `set_timings_master` (133 MHz, all four modes' arithmetic) | 8.0 ns |
| `write_read_16_sim` (1-byte write + 16-byte read through `I2c::transfer` against the model in halos-sim, simulator included) | 3.28 µs |

Control futures (`tests/send.rs`, debug build; `Send` when `M` is `Send +
Sync`): `init` 632 bytes, `I2c::transfer` 968 bytes.
The step benches run against `hw::NopHal` + `ArrayMmio`. `ArrayMmio`
stores are plain `Cell` stores, so the compiler may merge the 64 stores to
`IC_DATA_CMD` into one: the fill figure is the driver's own work (status
read, two level reads, the budget, the STOP/RESTART decisions, the mask
and threshold writes), and a real controller adds one MMIO store per
command on top. At 400 kHz a byte takes 22.5 µs on the wire, so the
driver's share of a transfer is negligible either way.

## Integrating

```text
cfg = Config::for_pci(PciKey::read_from(&pci))?     // pcidrv row; None = Linux would not bind
   // or, for a platform controller (device tree, ACPI, an LPSS cell):
cfg = Config::for_platform(clk_khz, &FwTimings { bus_freq_hz, sda_hold_ns, sda_fall_ns, scl_fall_ns })
cfg = cfg.with_acpi(&params)                       // if the firmware has SSCN/FMCN/FPCN/HSCN
let mut dw = Controller::new(bar0, cfg)?;          // or Controller::new(access::Swab(bar0), cfg)
dw.init(hal).await?;
Client::new(Addr::new(0x50)).write_read(&mut dw, hal, &[reg], &mut buf).await?;
let mut smbus = i2c::Emulated(&mut dw);       // SMBus clients
```

An Intel LPSS I2C function is two drivers, as in Linux: `halos-intel-lpss`
binds the PCI id, brings the function out of reset and remaps it
(`init`), and gives its input clock and `i2c-*-ns` properties; this crate
takes them as a platform controller. Neither crate depends on the other:

```text
lpss = intel_lpss::Controller::new(Window::new(&bar0, LPSS_PRIV_OFFSET),
         intel_lpss::Config::for_pci(key, bar0_bus_addr)?)?
lpss.init(hal)?
let Props::I2c { sda_hold_ns, sda_fall_ns, scl_fall_ns } = lpss.config().info.props
cfg = Config::for_platform(Some(lpss.clock_rate()? / 1000),
        &FwTimings { bus_freq_hz: acpi_speed, sda_hold_ns, sda_fall_ns, scl_fall_ns })
dw  = Controller::new(Window::new(&bar0, lpss.cells().dev.start), cfg)?
```

`I2c::transfer` polls the service step every `Timeouts::transfer.poll`
(Linux's `ACCESS_POLLING` interval). A caller with the interrupt wired
gives its interrupt context `dw.irq_handle()` (the register block alone,
`M: Clone`), calls `begin`, and on each interrupt runs `take_irq()` there
(it says whether the interrupt is ours and masks the line) and
`dw.on_irq(irq, &mut msgs)` wherever the controller lives (it clears,
moves the transfer and unmasks) until `Progress::Done`, then `end`. No
control operation holds the handle. On `Error::Timeout { waiting_for:
Wait::BusIdle }` or `Fault::BusStuck` run the platform's GPIO bus
recovery, then `recover`. The waits report themselves (`Event::Waited`,
with the last `IC_STATUS` for the register waits); the driver no longer
logs "timeout waiting for bus ready".

## Known gaps

* **Model-only**: no QEMU device, no hardware run.
* `MODEL_AMD_NAVI_GPU` boards attach but refuse transfers
  (`Unsupported::AmdNaviTransfer`): `amd_i2c_dw_xfer_quirk` (the
  write-each-read-command-twice polling sequence) is not implemented.
* No slave (target) mode (`i2c-designware-slave.c`), no AMD PSP / Bay
  Trail PUNIT bus semaphores (`acquire_lock`/`release_lock` are the
  caller's: hold the semaphore around each call), no AMD ISP glue, no
  `mscc,ocelot` SDA hold callback, no runtime PM.
* GPIO-based SCL recovery (`i2c_generic_scl_recovery`) is the caller's;
  the driver reports the condition and re-initialises in `recover`.
* The SDA-stuck bus clear (`IC_ENABLE[3]`, `IC_STATUS[11]`,
  `ABRT_SDA_STUCK_AT_LOW`) is from the `DW_apb_i2c` 2.02a databook, not
  Linux (which leaves it to GPIO recovery or AMD firmware); it runs only
  when the firmware left `BUS_CLEAR_CTRL` set, as Linux preserves that bit.
* Deliberate deviations from Linux: (1) the RESTART owed to a message's
  first command is kept in `Transfer` across steps; Linux keeps it in a
  local of `i2c_dw_xfer_msg`, so a new message that starts when the TX
  FIFO is full loses its RESTART bit (harmless on a direction change,
  which the controller restarts on its own; it merges two same-direction
  messages otherwise). (2) An `I2C_M_RECV_LEN` count that does not fit
  the caller's buffer finishes the bus transaction like Linux's invalid
  count but returns `BlockOverflow` (Linux's buffers always fit). (3)
  `ErrorKind` splits Linux's `-EREMOTEIO` into `NoAck` (address) and
  `DataNak` (data); a Linux glue layer maps both back to `-EREMOTEIO`
  (`halos-i2c`'s README). (4)
  `I2C_M_RECV_LEN` on a write message is ignored rather than stalling.
* Protocol-mangling flags other than `I2C_M_STOP` (`IGNORE_NAK`,
  `NO_RD_ACK`, `REV_DIR_ADDR`, `NOSTART`) are accepted and ignored, as
  Linux's DesignWare driver does despite advertising the capability.
* Device-tree properties and ACPI evaluation are the caller's (`Config`
  fields, `Config::with_acpi`, `timing::adjust_bus_speed`); DMI quirks
  (`i2c_dw_no_acpi_params`) likewise.
* The model's byte timing is nine SCL periods from the counts; it does
  not model rise/fall times, spike suppression or bus capacitance.
