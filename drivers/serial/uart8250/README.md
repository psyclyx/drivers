# halos-uart8250

A pure, verified, `no_std` driver for the 8250/16450/16550/16650/16750/16C950
family of UARTs. It is the hardware knowledge of Linux
`drivers/tty/serial/8250/8250_port.c` (port detection, FIFO sizing and
handling, baud and line programming, modem control, the THRE/TXEN bug tests,
every quirk bit Linux acts on) without the kernel: no tty layer, no
`uart_port`, no interrupt chaining, no runtime PM. No allocation, no locks, no
atomics, no `unsafe`, no DMA.

The crate builds for `wasm32-unknown-unknown` and `x86_64-unknown-none`; the
same code drives the model under `wasmtime`
(`drivers/serial/uart8250/model/examples/uart8250_wasm_demo.rs`).

## Scope

| Implemented | Where |
|-------------|-------|
| The eight registers with `serial_reg.h` names (`RX/TX IER IIR/FCR LCR MCR LSR MSR SCR`, `DLL/DLM`, `EFR`, the 16C950 `ICR` indexed access) as `bitfield!` types; `regshift` and access width (`UPIO_PORT`/`MEM`/`MEM16`/`MEM32`) as `Regs`; the `hw::regs!` map `regs::map::UART8250` (the `regshift 0` file) and its strided forms `UART8250_SHIFT2` / `UART8250_MEM32` (`regs::map::for_port` picks one per port) for tracers | `regs.rs` |
| Divisor math (`serial8250_get_divisor()`, round-closest, `UPF_MAGIC_MULTIPLIER`, `UART_BUG_QUOT`), `LCR` from line settings, `IIR` decode with priorities, `LSR`/`MSR` decode, receive-status classification | `wire/` |
| `uart_config[]` (every `PORT_*` row: FIFO size, `tx_loadsz`, `FCR`, rx trigger levels, `UART_CAP_*`), `UART_BUG_*`, the `UPF_*` flags it reads | `quirks.rs` |
| `autoconfig()`: scratch/`IER` existence tests, the loopback test (`UPF_SKIP_TEST`), `autoconfig_8250()`, `autoconfig_16550a()` (16750 `FCR7_64BYTE`, NS16550A, XScale, U6), `autoconfig_has_efr()` (ST16650/V2, 16850, 16C950 via `ICR`), `size_fifo()` on the full probe; `serial8250_do_startup()` with the THRE and TXEN tests; `serial8250_do_set_termios()`; `serial8250_do_shutdown()`; `set_mctrl`/`get_mctrl`/`break_ctl`; `serial8250_clear_fifos()`/`clear_and_reinit_fifos()`; `wait_for_xmitr()` with its bounds | `ctrl.rs` |
| Data path: `THRE`-gated byte and `tx_loadsz` FIFO fill, `LSR`-gated receive with status, modem status with saved deltas; interrupt path: `IrqHandle::take_irq` (`IIR` + `LSR`, no `Hal`) → `Irq` → `Controller::on_irq` (`serial8250_handle_irq_locked()`'s saved bits and FIFO recovery) → `Work` | `io.rs` |
| `Config::pc_com()` (`SERIAL_PORT_DFNS`), `Config::fixed()`, and `Config::for_pci(PciKey)` (class only) for `serial_pci_tbl`'s class rows (`pbn_default`: QEMU `pci-serial`, any 16550-class function) | `ctrl.rs` |

### Linux files covered

* `drivers/tty/serial/8250/8250_port.c`: `uart_config[]`, `autoconfig`,
  `autoconfig_read_divisor_id`, `autoconfig_has_efr`, `autoconfig_8250`,
  `autoconfig_16550a`, `size_fifo`, `broken_efr`, `serial8250_clear_fifos`,
  `serial8250_clear_and_reinit_fifos`, `serial8250_do_startup`,
  `serial8250_THRE_test`, `serial8250_iir_txen_test`, `serial8250_do_shutdown`,
  `serial8250_do_set_termios`, `serial8250_get_divisor`, `serial8250_compute_lcr`,
  `serial8250_do_set_mctrl`, `serial8250_do_get_mctrl`, `serial8250_break_ctl`,
  `serial8250_rx_chars`/`serial8250_read_char`, `serial8250_tx_chars`,
  `serial8250_modem_status`, `serial8250_handle_irq`, `wait_for_xmitr`,
  `serial_icr_read`/`serial_icr_write`.
* `drivers/tty/serial/8250/8250_pci.c`: `serial_pci_is_class_communication`,
  the class rows of `serial_pci_tbl`, `pbn_default`, `setup_port` defaults.
* `include/uapi/linux/serial_reg.h`, `include/linux/serial_core.h` (`UPF_*`),
  `drivers/tty/serial/8250/8250.h` (`UART_CAP_*`, `UART_BUG_*`),
  `arch/x86/include/asm/serial.h` (`SERIAL_PORT_DFNS`).

## Layout and ownership

```text
src/lib.rs      crate docs: layers, ownership, waiting, Lifecycle, kernel wiring
src/regs.rs     register indices, bitfield! types, the regshift/width view, the hw::regs! map
src/wire/       divisor.rs line.rs irq.rs status.rs: pure codecs, usable alone
src/quirks.rs   PortType, PortConfig (uart_config[]), Caps, Bugs, PortFlags
src/ctrl.rs     Config + Timeouts::LINUX (configured), Detected (observed), State (staged!), Controller: detection, startup, termios, shutdown, modem control
src/io.rs       the sync data path on the same Controller; IrqHandle, Irq, Work
src/error.rs    hw::errors! vocabulary: Wait, Invalid, Unsupported (Error = hw::Error<Vocab>)
src/proofs.rs   Kani harnesses (cfg(kani))
tests/          scenario tests against halos-uart8250-model through halos-sim
benches/        criterion data path against ArrayMmio
```

One mutable value per port: `Controller<M>` owns the shadows of the chip's
write-only and banked registers (`LCR`, `MCR`, `IER`, `FCR`, the 16C950 `ACR`), the
`Detected` value (type, capabilities, FIFO size, `UART_BUG_*`), and the saved
`LSR`/`MSR` flags. Configuration (`Config`, from the caller or `for_pci`) is
never changed after attach; what `autoconfig` and `startup` observe is
`Detected`, returned by both and readable with `detected()`. Every
status-changing method takes `&mut self`, so an interrupt handler and a writer
share it under the caller's lock. No DMA, so no fences.

## Verification

| Component | Tier | How |
|-----------|------|-----|
| `wire::divisor` | T3 | Kani: `divisor_is_round_closest` (every clock, rates up to 2^26), `latch_values` (every divisor and `UART_BUG_QUOT`), `divisor_for_bounds` (which divisor is latched, for every clock, rate and quirk, whatever the divisions give), `ranges_and_rates` (no overflow up to 4 GHz); proptests over every clock: result in range and closest, `UART_BUG_QUOT` never leaves a zero low byte |
| `wire::line`, `wire::irq`, `wire::status` | T3 | Kani: `lcr_roundtrip`, `iir_decode`, `status_codecs`; proptest round trips and Linux's values |
| `regs` placement | T3 | Kani: `regs_offsets` (register `n` at `n << regshift` for every width with the stride `Controller::new` accepts); unit tests against `serial_reg.h` |
| `quirks` | T3 | Kani: `port_table_consistent` (every `uart_config[]` row: FIFO implies `UART_CAP_FIFO` and `tx_loadsz <= fifo_size`, `PORT_*` round trip, the TXEN decision); unit tests: `UPF_*` bit numbers, `PORT_*` numbers round-trip, `uart_config[]` spot checks |
| Detection, startup, termios, shutdown | T2 | 13 bring-up scenarios: attach touches nothing, `Detected` returned and the configuration untouched (with the lifecycle events), control futures `Send`, bad configs, 8250/16450/16550/16550A told apart (a 16750 reads as a 16550A without the full probe), the 16750 on the full probe, the probe sequence in Linux's order, the loopback test, `do_startup` and `do_set_termios` write order and widths, shutdown, unknown FIFO code, PCI class binding |
| Data path | T2 | 9 I/O scenarios: loopback through the FIFO, FIFO-less port, `IIR` priorities through `take_irq`/`on_irq`, an `IrqHandle` keeping a break's error bits for the next read, modem lines under loopback, overrun reported once, per-byte line status, `regshift 2` dword port, blocking helpers on the clock |
| Fault handling | T2 | 12 fault scenarios: dead port, vanished port (`Gone`), the chip leaving during each `autoconfig` test (`Gone`), a departed port receiving nothing, loopback failure, stuck transmitter times out in two frame times, THRE bug, TXEN bug (and `UPQ_NO_TXEN_TEST`), `clear_and_reinit_fifos` |
| Audits (`tests/audit.rs`) | T2 | `probe::audit::fences` and `audit::sync` clean over bring-up, loopback I/O, an interrupt and shutdown, and over a `regshift 2` dword port against `map::UART8250_MEM32` (every access lands on a named row); surprise removal (`probe::fault::GoneAfter`) after every access of `autoconfig` + `startup` + termios + two bytes + drain, for seven chip/probe combinations (8250, 16450, 16550, 16550A on the PC flags; 16550A, 16750, 16450 on the full probe with the THRE test): bring-up is `Gone` or the intact result, and `autoconfig` alone never reports a port type decoded from all ones. Findings fixed, each with a regression test in `tests/faults.rs`: the `IER` test, the loopback `MSR` read, an `IIR` of all ones and the scratch test decided "no port" / "8250" / "16550A" on a departed chip (now `Gone`, with `serial8250_do_startup()`'s LSR safety check made at the end of `autoconfig` too), and `read_byte` returned `0xff` with every error flag forever on an all-ones `LSR` (now `None`) |
| Driver vs model | T1 | 2 proptests: `configure` for any line/baud matches the model's decoded state; loopback preserves byte order |
| Whole stack | T2+ | `uart8250_wasm_demo` under `wasmtime` |

Counts: 19 unit/proptest tests in `src/`, 41 scenario/property/audit tests in
`tests/` (49 → 60 in cohesion pass 4); `scripts/kani.sh -p halos-uart8250` runs 9 harnesses.

## Performance

Measured before cohesion pass 4 and not re-run since.

`cargo bench -p halos-uart8250` (criterion, `ArrayMmio`, x86_64, release
profile, a fixed 16550A):

| Benchmark | What it measures | Time |
|-----------|------------------|------|
| `write_byte` | `LSR` load, `THRE` test, `THR` store | 2.6 ns |
| `write_fifo_16` | `LSR` check and 16 `THR` stores (`tx_loadsz`) | 22.0 ns |
| `read_byte` | `LSR` load, `RX` load, status classification | 4.9 ns |
| `read_byte_empty` | `LSR` load, nothing ready | 3.4 ns |
| `take_irq` | `IIR` load and decode, `LSR` load when pending | not re-measured (was 5.8 ns as `poll_irq`, `IIR` only) |

`benches/datapath.rs::probe_write_byte` is the `#[inline(never)]` entry for
`cargo asm`.

## Integrating

```text
cfg  = Config::pc_com()                        // or Config::for_pci(PciKey::read_from(&pci))? / Config::fixed(..)
uart = Controller::new(PortWindow::new(ports, 0x3f8), cfg)?   // touches nothing
found = uart.autoconfig(hal).await?            // Detected { port_type: Port16550A, fifo_size: 16, .. } on QEMU
found = uart.startup(hal).await?               // found.bugs: UART_BUG_THRE/TXEN observed
uart.configure(LineSettings::EIGHT_N1, 115_200, false)?
uart.set_mctrl(Mctrl { dtr: true, rts: true, ..Mctrl::NONE })
tx:  sent += uart.write_fifo(&buf[sent..])     // 0 when THRE is clear; wait_for_xmitr for a console
rx:  while let Some((byte, status)) = uart.read_byte() { .. }
irq: let w = uart.on_irq(handle.take_irq());  // handle = uart.irq_handle() (M: Clone), in the IRQ context
     if w.rx { drain read_byte } if w.tx { write_fifo } if w.modem { modem_status() }
stop: uart.shutdown(hal)                       // hal: Diag, for the lifecycle event only
```

For a PCI function the ports sit in the first I/O BAR `PCI_UART_OFFSET` (8)
bytes apart, `len / 8` of them (`serial_pci_guess_board()`).

## Embedding

* Generic over exactly what it touches: `Controller<M: Mmio>`; the waits
  (`autoconfig`, `startup`, `wait_for_xmitr`, the blocking helpers) ask for
  `H: Sleep + Diag`, `shutdown` for `H: Diag` (only to report the
  transition); every data-path method takes no environment.
* Interrupts: `irq_handle()` (when `M: Clone`) gives the interrupt context
  an `IrqHandle` holding only the register view; `take_irq()` reads `IIR`
  and, when pending, `LSR`, and returns a `Copy` `Irq`. It has no `Hal`
  parameter, so it cannot log or wait. The owner of the controller applies
  it with `on_irq(irq) -> Work`.
* Configuration vs observation: `Config` (from the caller or `for_pci`) is
  never mutated; `autoconfig` and `startup` return `Detected` (port type,
  `uart_config[]` row, `UART_BUG_*` seen by the THRE/TXEN tests).
* Control futures are `Send` when `M: Sync` (they hold a borrow of the
  register view across sleeps; `tests/bringup.rs::control_futures_are_send`).
  Sizes in a debug build: `autoconfig` 168 bytes, `startup` 360,
  `wait_for_xmitr` 280.
* Every wait is labelled (`Wait::{TxEmpty, Cts, RxReady}`) and reports an
  `Event::Waited`; `State` (`New → Probed → Running → Shutdown`) reports
  `Event::Entered`. Log lines carry no prefix (the sink adds `uart8250`).

## Known gaps

* `8250_pci.c`'s per-vendor rows and their `init`/`setup` quirks (Oxford,
  Exar, Timedia, SIIG, Titan, NetMos, multiport boards indexed by BAR) are not
  ported: `for_pci` covers only the class rows Linux falls back to. The
  sub-drivers with their own register quirks (`8250_dw`, `8250_exar`,
  `8250_omap`, `8250_mid`, `8250_lpss`, ...) are out of scope.
* No DMA (`8250_dma.c`), no RS485 (`serial8250_em485_*`), no runtime PM, no
  `rx_trig_bytes` sysfs knob beyond `PortConfig::fcr_rxtrig_for`.
* The interrupt chain of `8250_core.c` (`serial8250_interrupt` walking shared
  IRQs) and the console's `serial8250_console_write` are the caller's; the
  blocking helpers cover the console's per-byte wait.
* `UPF_SHARE_IRQ` is not modelled (the driver never reads it).
* The model emulates 8250, 16450, 16550, 16550A and 16750 only, so the
  `autoconfig_has_efr()` branch (ST16650/V2, 16850, 16C950 through `ICR`) and
  `broken_efr()` are implemented from Linux but not exercised by a scenario.
* `regs::map::for_port` has maps for `regshift 0` bytes, `regshift 2` bytes
  and `regshift 2` dwords (`UART8250`, `UART8250_SHIFT2`, `UART8250_MEM32`);
  `UPIO_MEM16` and other shifts have none.
* A transmit on a departed port is not an error on the data path:
  `tx_ready` sees `THRE` in an all-ones `LSR` and `write_fifo` writes into
  nothing; the next `wait_for_xmitr` reports `Gone`.
