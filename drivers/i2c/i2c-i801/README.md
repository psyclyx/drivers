# halos-i2c-i801

A pure, verified, `no_std` driver for the Intel ICH/PCH SMBus host
controller (82801AA through Nova Lake): the hardware knowledge of Linux
`drivers/i2c/busses/i2c-i801.c` expressed as plain values with every effect
behind a trait the caller implements. No allocation, no locks, no atomics,
no `unsafe`, no DMA.

The controller is a `i2c::Smbus` adapter, so any client written against
`halos-i2c` (an SPD reader, a hwmon sensor, an SMBus battery) runs on it. The
crate builds for `wasm32-unknown-unknown` and `x86_64-unknown-none`; the
same code drives the model under `wasmtime`
(`drivers/i2c/i2c-i801/model/examples/i801_wasm_demo.rs`) and QEMU q35's
ICH9 SMBus with its eight SPD EEPROMs on bare metal (`harness/boot-qemu-x86`,
scenario `i2c_i801_spd_eeprom`).

## Scope

| Implemented | Where |
|-------------|-------|
| The SMBus register block (`SMBHSTSTS` .. `SMBNTFDDAT`) and `SMBHSTCFG` with Linux's names and bits, the `I801_*` transaction types, `STATUS_FLAGS`/`STATUS_ERROR_FLAGS` | `regs.rs` |
| `FEATURE_*` as `Features` (Linux bit numbers), all 70 rows of `i801_ids[]` with each chip's feature set and name, `disable_features` and the BLOCK_PROC rule (`apply_disable`), the SMI#/no-IRQ/Host-Notify rules (`apply_probe`) | `quirks.rs` |
| `Config::for_pci(PciKey)` (the table row via `quirks_for`, `Retries::LINUX` (`arbitration`: `adapter.retries` = 3), `Timeouts::LINUX`: `transaction: Bound` of `adapter.timeout` = 200 ms polled every 250 µs), `with_disabled`, `with_irq`; `SmbusBar::read_from` (unassigned `SMBBAR` → "upgrade BIOS"; BAR 0 MMIO preferred when present) | `ctrl.rs` |
| `Controller::new` (all-ones test on `SMBHSTCNT`, writes nothing), `init_pci` (sync, only logs; `i801_setup_hstcfg`: `HST_EN`, SMBus timing; SMI# recorded in `Saved`, and `features()` then drops the IRQ feature: the attach-time feature set is never mutated; `SPD_WD` noted; `SMBAUXCTL` CRC/E32B cleared; `SMBHSTCNT`/`SMBSLVCMD` saved), `restore` (`i801_disable_host_notify` + `i801_restore_regs`), `enable_host_notify`/`disable_host_notify`, `irq_handle()` → `IrqHandle::take_irq` (and `Controller::take_irq`; `i801_host_notify_isr`: register-only, no `hal`), `func` (`i801_func`) | `ctrl.rs` |
| `i801_access`: `check_pre` (busy → `Busy`, stale flags and CRCE cleared), hardware PEC on/off around the transaction, `i801_simple_transaction` (quick, byte, byte data, word data, process call), `i801_block_transaction_by_block` (32-byte buffer, block and block process call), `i801_block_transaction_byte_by_byte` polled (`BYTE_DONE` handshakes, `LAST_BYTE`, the `SMBUS_LEN_SENTINEL` length discovery and its drain-on-bad-length recovery), `i801_i2c_block_transaction` (command in `SMBHSTDAT1` for reads, R/W# per `SPD_WD`, `SMBHSTCFG_I2C_EN` around writes), `check_post` (the kill sequence on timeout; `BUS_ERR` > `DEV_ERR` (PEC or no response) > `FAILED`), the final `INUSE_STS | STATUS_FLAGS` release; `__i2c_smbus_xfer`'s retry on lost arbitration | `xfer.rs` |
| `hw::errors!` vocabulary: `Wait` (`Transaction`, `ByteDone`, `Drain`, `Kill`), `Invalid`, `Unsupported`, and `Fault` (`Busy`, `NoResponse`, `Pec`, `ArbitrationLost`, `Killed`, `BadBlockLength`); `Error = hw::Error<Vocab>` (`Timeout`, `Gone`, `Invalid`, `Unsupported`, `Device(Fault)`), an `i2c::BusError` through `i2c::FaultKind`. No errno. | `error.rs` |

### Linux files covered

* `drivers/i2c/busses/i2c-i801.c`: the register and bit definitions, the
  id table and feature sets, `i801_check_pre`, `i801_check_post`,
  `i801_wait_intr`, `i801_wait_byte_done`, `i801_get_block_len`,
  `i801_check_and_clear_pec_error`, `i801_transaction` (polled),
  `i801_block_transaction_by_block`, `i801_block_transaction_byte_by_byte`
  (polled), `i801_set_hstadd`, `i801_simple_transaction`,
  `i801_smbus_block_transaction`, `i801_i2c_block_transaction`,
  `i801_access`, `i801_func`, `i801_enable_host_notify`,
  `i801_disable_host_notify`, `i801_host_notify_isr`, `i801_setup_hstcfg`,
  `i801_restore_regs`, the hardware half of `i801_probe`/`i801_remove`.
* `drivers/i2c/i2c-core-smbus.c`: `__i2c_smbus_xfer`'s argument check and
  retry on `-EAGAIN` (the rest of the core is in `halos-i2c`).

Deviations from Linux, each deliberate:

* Transactions are always polled (Linux's path without `FEATURE_IRQ`); an
  interrupt line is used only for Host Notify (`IrqHandle::take_irq` from
  the ISR). `FEATURE_IRQ` is still tracked so the Host Notify rule holds.
* The controller owns its `PciConfig` handle: the i801 writes `SMBHSTCFG`
  around every I2C block write, not only at probe.
* Arguments are checked before the hardware is touched: an unsupported I2C
  block read or block process call, a 10-bit address or an illegal block
  length is refused without the kill sequence Linux runs on it (Linux
  reaches `i801_check_post` with a negative status and reports
  `-ETIMEDOUT`). A target's illegal block count still runs the kill
  sequence but is reported as `Fault::BadBlockLength`, not as a timeout.
* The bad-block-length drain (`while (HOST_BUSY) BYTE_DONE`) is bounded by
  `Timeouts::transaction`.
* `wait_byte_done` also ends on `INTR` with the host idle. QEMU's
  `pm_smbus` delivers the last byte of an I2C block read that way (no
  `BYTE_DONE` once `LAST_BYTE` is set), where Linux's polled loop would
  time out; on hardware `INTR` only follows the last handshake. Found by
  the QEMU scenario; the model reproduces both behaviours
  (`ModelConfig::qemu_last_byte`).
* `SmbusBar::read_from` refuses an I/O BAR above the 16-bit port space
  instead of truncating it (found by Kani).
* `SMBHSTSTS_FAILED` is `Fault::Killed`: the host only sets it when told to
  stop (`SMBHSTCNT_KILL`), so on a transaction this driver did not kill it
  means another agent (firmware) did. Linux returns `-EIO` ("Transaction
  failed").
* A timed-out wait reports itself (`Event::Waited` with its label and
  bound) and the error carries the last `SMBHSTSTS` (`Timeout::last`);
  the driver no longer logs its own timeouts.
* The "No response" debug line is not logged (a bus scan would log it per
  empty address); the error carries it.

## Layout and ownership

```text
src/lib.rs     crate docs: layers, ownership, concurrency, waiting, Lifecycle, kernel wiring
src/regs.rs    the `hw::regs!` map I801 (register block), SMBHSTCFG, bitfields, I801_* types, hstadd()
src/quirks.rs  Features, FEATURES_ICH4/5, I801_IDS (70 rows), board_for, quirks_for (PciKey), apply_disable, apply_probe
src/ctrl.rs    Timeouts, Config, SmbusBar, Saved, HostNotify, Irq, IrqHandle, Controller (new, init_pci, host notify, restore)
src/xfer.rs    plan(), classify() (pure); the polled transaction engine; impl Adapter + Smbus
src/error.rs   the errors! table: Wait, Invalid, Unsupported, Fault; FaultKind
src/proofs.rs  Kani harnesses (cfg(kani))
tests/         smbus.rs faults.rs audit.rs prop.rs send.rs against halos-i2c-i801-model through halos-sim
benches/       criterion: plan/classify, a whole transaction over ArrayMmio + NopHal, transactions over the model
```

```text
Controller<M: Mmio, C: PciConfig>   one per SMBus function; owns the register block,
  │                                 the config-space handle, the Config and what probe saved
  ├─ new / init_pci / restore       attach, take the host from firmware, give it back
  ├─ smbus_xfer / access            async, &mut self; one transaction at a time (i2c::Smbus)
  ├─ enable_host_notify / irq_handle  sync
IrqHandle<M>                        Clone, register-only: take_irq() in the interrupt context
  └─ config() / features() / func() / saved() / spd_write_disabled()
xfer::plan / xfer::classify         pure; usable alone
```

There is no DMA and therefore no fence: register accesses are ordered by
the `Mmio` contract. On x86 the register handle is a `hw::PortWindow`
over the caller's `PortIo` at the `SMBBAR` port (with `PCI_COMMAND_IO`
enabled by the caller, as `pci_enable_device` does).

## Verification

Tiers per `ARCHITECTURE.md`. T0 (forbid unsafe, pedantic clippy clean,
wasm32 and `x86_64-unknown-none` builds) holds for the whole crate.

| Component | Tier | Evidence |
|-----------|------|----------|
| `regs` | T3 | unit test of Linux's values; Kani `hstadd_roundtrip` |
| `quirks` | T3 | unit tests (70 unique rows, ICH9/ICH3/ICH row values, probe rules); proptest `feature_rules`; Kani `feature_rules` (every table value, every disable mask, both SMI/IRQ inputs) |
| `xfer::plan` | T3 | proptest `plan_matches_reference` (a per-protocol table of what `i801_access` does, random features/lengths/addresses/SPD_WD); Kani `plan_is_sound` (all protocols, 7- and 10-bit addresses, all lengths, all feature sets) |
| `xfer::classify` | T3 | exhaustive unit test over all 256 statuses × CRCE against Linux's sequential overrides; Kani `classify_ladder` |
| `SmbusBar` | T3 | unit test; Kani `bar_choice` (found the 16-bit truncation) |
| control path and transaction engine | T2 | 16 scenario tests: attach writes nothing, `init_pci` (HST_EN, I2C_EN cleared, AUXCTL cleared, restore), quick scan finds exactly the targets, Linux's register order for Read Byte Data (`HSTADD`, `HSTCMD`, `HSTCNT=0x48`, final `HSTSTS=0xde`), word/byte/process call, block write+read through the buffer (32 `BLKDAT` writes, E32B on/off), byte-by-byte block read (sentinel, `LAST_BYTE`, one `BYTE_DONE` per byte), I2C block read for 1/2/5/32 bytes (command in `DAT1`, `LAST_BYTE` up front only for 1), I2C block write (`I2C_EN` around it, restored), block process call, hardware PEC on writes and reads, raw `Xfer`/`Data`, Host Notify (latched, acknowledged, irq line, restored), no IRQ → no Host Notify, `SPD_WD` (R/W# set on I2C block read, writes refused), 256 bytes written and read back, QEMU's last-byte semantics; 12 fault tests: vanish before/after attach, NAK, hang → kill → recovery, hang through kill, byte-by-byte hang, lost arbitration retried 3 times then reported, busy host refused after one read, illegal block count (0, 33, 255) through the buffer and (0, 40) byte by byte with the drain, corrupted PEC, unsupported features refused before any access; `audit` 3: fence and sync audits clean over bring-up and transactions (no DMA: trivially, kept as the regression), and surprise removal at every one of the 993 accesses (register block and configuration space through one `probe::fault::Removal`, under `Sim::run_within`) of probe, `init_pci`, Host Notify, byte/word/PEC/I2C-block transactions (block buffer and byte by byte), a hang through the kill sequence and the read after it (every value read checked against the EEPROM): always `Gone` (or `Ok` having lost no read); the `Removal` sweep found nothing new. The earlier `GoneAfter` sweep found a read transaction returning the `0xff` an absent controller's data register reads as data; `access` now re-reads `SMBHSTSTS` when a returned byte is `0xff` (not in Linux) and all ones there is `Gone`; proptest `eeprom_traffic_matches_reference` (random mixes of 8 transaction types against a reference array, with and without the block buffer) |
| whole stack | T2+ | `wasmtime` demo; QEMU q35 ICH9 SMBus (`i2c_i801_spd_eeprom`: quick scan finds 0x50..0x57, SPD header, byte/word/I2C block/SMBus block round trips, restore) |

* Tests: 41 (4 unit, 16 scenario, 12 fault, 3 audit, 5 property, 1 `Send` check) plus 2 in the model.
* Kani: `scripts/kani.sh -p halos-i2c-i801` → 5 harnesses, 5 verified, 0 failures (about 10 s).
* Miri (before cohesion pass 4, not re-run): all 37 tests passed under `MIRIFLAGS=-Zmiri-disable-isolation PROPTEST_CASES=4 miri test -p halos-i2c-i801` (and the 15 of `halos-i2c`).
* T4 (register-trace equivalence with Linux) is not claimed: the scenarios
  assert Linux's ordering, but no Linux trace was captured to diff against.

## Performance

`cargo bench -p halos-i2c-i801 --bench datapath`, release profile, x86_64,
one core; measured before cohesion pass 4 and not re-run since:

| Benchmark | Time | Meaning |
|-----------|------|---------|
| `plan_block_read` | 7.5 ns | deciding how to run an SMBus block read |
| `classify_status` | 5.6 ns | the status → error ladder |
| `read_byte_data_arraymmio` | 19 ns | a whole Read Byte Data through `Client` and `smbus_xfer` against `ArrayMmio` + `NopHal` (status preset to done): check_pre, AUXCTL, address, command, START, one poll, DAT0, release |
| `take_irq_idle` | 1.5 ns | `IrqHandle::take_irq` when nothing arrived (one load, one test; measured as `poll_host_notify_idle` before pass 4) |
| `read_byte_data_sim` | 0.16 µs | the same against the controller model in halos-sim (upper bound on the driver's share) |
| `read_i2c_block_32_sim` | 2.3 µs | a 32-byte I2C block read, byte by byte, against the model |

Real transactions are bounded by the bus: at 100 kHz a Read Byte Data is
about 0.4 ms on the wire and Linux polls every 250 µs.

Control futures (`tests/send.rs`, debug build; `Send` when `M` and `C` are
`Send + Sync`, here `hw::testing::{ZeroMmio, ZeroConfig}`): `smbus_xfer`
576 bytes, `Client::read_byte_data` 688 bytes. An embedder that pins them
in statics sizes the slot from these.

## Integrating

Implement `hw::Mmio` over the register block (`PortWindow` at the port
`SmbusBar::read_from` returns, after setting `PCI_COMMAND_IO`; or a memory
window for `SmbusBar::Mem`), `hw::PciConfig` bound to the function,
and `Sleep + Diag` (no `Barrier`: no DMA). Then:

1. `Config::for_pci(PciKey::read_from(&pci))` (`None`: not an i801), optionally
   `.with_disabled(Features::..)` (`disable_features`) and
   `.with_irq(has_irq_line)`.
2. `Controller::new(regs, pci, cfg)?`, then `init_pci(hal)?`.
3. Clients: `i2c::Client::new(addr).read_byte_data(&mut ctrl, hal, cmd).await`
   and friends, or `ctrl.smbus_xfer(hal, &xfer, &mut data).await`.
4. With an interrupt line: `enable_host_notify()`, `let irq =
   ctrl.irq_handle()` (`M: Clone`), and in the ISR
   `if let Some(n) = irq.take_irq().host_notify { .. }`; the handle never
   needs the controller a transaction may be holding.
5. On remove/shutdown: `restore()`.

ACPI may own the controller (`i801_acpi_io_handler`); arbitrating that is
the caller's, as is the TCO watchdog and the GPIO mux platform devices.

## Known gaps

* Interrupt-driven transactions (`FEATURE_IRQ`'s ISR path, `i801_isr`'s
  byte-by-byte handling) are not implemented; transactions are polled. Host
  Notify is the only interrupt use.
* Not ported: the ACPI operation-region handler and `acpi_lock`, the TCO
  watchdog platform device (`i801_add_tco`, `FEATURE_TCO_*` are carried in
  the table only), the GPIO mux (`CONFIG_I2C_I801_MUX`), DMI-driven client
  instantiation (`i801_probe_optional_targets`, apanel, SPD registration),
  runtime PM, suspend/resume (`i801_suspend`/`i801_resume` are
  `restore` + `init_pci`).
* SMBus Alert (`SMBALERT_STS`) is cleared, not delivered.
* T4 trace equivalence with Linux is not claimed.
