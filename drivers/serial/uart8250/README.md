# pure-uart8250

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
| The eight registers with `serial_reg.h` names (`RX/TX IER IIR/FCR LCR MCR LSR MSR SCR`, `DLL/DLM`, `EFR`, the 16C950 `ICR` indexed access) as `bitfield!` types; `regshift` and access width (`UPIO_PORT`/`MEM`/`MEM16`/`MEM32`) as `Regs` | `regs.rs` |
| Divisor math (`serial8250_get_divisor()`, round-closest, `UPF_MAGIC_MULTIPLIER`, `UART_BUG_QUOT`), `LCR` from line settings, `IIR` decode with priorities, `LSR`/`MSR` decode, receive-status classification | `wire/` |
| `uart_config[]` (every `PORT_*` row: FIFO size, `tx_loadsz`, `FCR`, rx trigger levels, `UART_CAP_*`), `UART_BUG_*`, the `UPF_*` flags it reads | `quirks.rs` |
| `autoconfig()`: scratch/`IER` existence tests, the loopback test (`UPF_SKIP_TEST`), `autoconfig_8250()`, `autoconfig_16550a()` (16750 `FCR7_64BYTE`, NS16550A, XScale, U6), `autoconfig_has_efr()` (ST16650/V2, 16850, 16C950 via `ICR`), `size_fifo()` on the full probe; `serial8250_do_startup()` with the THRE and TXEN tests; `serial8250_do_set_termios()`; `serial8250_do_shutdown()`; `set_mctrl`/`get_mctrl`/`break_ctl`; `serial8250_clear_fifos()`/`clear_and_reinit_fifos()`; `wait_for_xmitr()` with its bounds | `ctrl.rs` |
| Data path: `THRE`-gated byte and `tx_loadsz` FIFO fill, `LSR`-gated receive with status, `IIR` poll, modem status with saved deltas | `io.rs` |
| `Config::pc_com()` (`SERIAL_PORT_DFNS`), `Config::fixed()`, and `Config::for_pci(class)`/`for_pci_config()` for `serial_pci_tbl`'s class rows (`pbn_default`: QEMU `pci-serial`, any 16550-class function) | `ctrl.rs` |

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
src/regs.rs     register map and the regshift/width view
src/wire/       divisor.rs line.rs irq.rs status.rs: pure codecs, usable alone
src/quirks.rs   PortType, PortConfig (uart_config[]), Caps, Bugs, PortFlags
src/ctrl.rs     Config, Timeouts::LINUX, Controller: detection, startup, termios, shutdown, modem control
src/io.rs       the sync data path on the same Controller
src/error.rs    Error { Timeout, ControllerGone, Invalid, Unsupported }, Wait, Invalid, Unsupported
src/proofs.rs   Kani harnesses (cfg(kani))
tests/          scenario tests against pure-uart8250-model through pure-sim
benches/        criterion data path against ArrayMmio
```

One mutable value per port: `Controller<M>` owns the shadow registers Linux
keeps in `struct uart_8250_port` (`lcr`, `mcr`, `ier`, `fcr`, `acr`), the
detected type, capabilities and bugs, and the saved `LSR`/`MSR` flags. Every
status-changing method takes `&mut self`, so an interrupt handler and a writer
share it under the caller's lock. No DMA, so no fences.

## Verification

| Component | Tier | How |
|-----------|------|-----|
| `wire::divisor` | T3 | Kani: `divisor_is_round_closest` (every clock, rates up to 2^26), `divisor_for_bounds` (every rate and quirk at the 1.8432, 14.7456, 24, 48 and 200 MHz clocks: symbolic-clock division does not finish in CBMC); proptests over every clock: result in range and closest, `UART_BUG_QUOT` never leaves a zero low byte |
| `wire::line`, `wire::irq`, `wire::status` | T3 | Kani: `lcr_roundtrip`, `iir_decode`, `status_codecs`; proptest round trips and Linux's values |
| `regs` placement | T3 | Kani: `regs_offsets` (register `n` at `n << regshift` for every width with the stride `Controller::new` accepts); unit tests against `serial_reg.h` |
| `quirks` | T3 | Kani: `port_table_consistent` (every `uart_config[]` row: FIFO implies `UART_CAP_FIFO` and `tx_loadsz <= fifo_size`, `PORT_*` round trip, the TXEN decision); unit tests: `UPF_*` bit numbers, `PORT_*` numbers round-trip, `uart_config[]` spot checks |
| Detection, startup, termios, shutdown | T2 | 12 bring-up scenarios: attach touches nothing, bad configs, 8250/16450/16550/16550A told apart (a 16750 reads as a 16550A without the full probe), the 16750 on the full probe, the probe sequence in Linux's order, the loopback test, `do_startup` and `do_set_termios` write order and widths, shutdown, unknown FIFO code, PCI class binding |
| Data path | T2 | 8 I/O scenarios: loopback through the FIFO, FIFO-less port, `IIR` priorities, modem lines under loopback, overrun reported once, per-byte line status, `regshift 2` dword port, blocking helpers on the clock |
| Fault handling | T2 | 7 fault scenarios: dead port, vanished port (`ControllerGone`), loopback failure, stuck transmitter times out in two frame times, THRE bug, TXEN bug (and `UPQ_NO_TXEN_TEST`), `clear_and_reinit_fifos` |
| Driver vs model | T1 | 2 proptests: `configure` for any line/baud matches the model's decoded state; loopback preserves byte order |
| Whole stack | T2+ | `uart8250_wasm_demo` under `wasmtime` |

Counts: 17 unit/proptest tests in `src/`, 28 scenario/property tests in
`tests/`; `scripts/kani.sh -p pure-uart8250` runs 7 harnesses (about 1 min, `divisor_for_bounds` the longest).

## Performance

`cargo bench -p pure-uart8250` (criterion, `ArrayMmio`, x86_64, release
profile, a fixed 16550A):

| Benchmark | What it measures | Time |
|-----------|------------------|------|
| `write_byte` | `LSR` load, `THRE` test, `THR` store | 2.6 ns |
| `write_fifo_16` | `LSR` check and 16 `THR` stores (`tx_loadsz`) | 22.0 ns |
| `read_byte` | `LSR` load, `RX` load, status classification | 4.9 ns |
| `read_byte_empty` | `LSR` load, nothing ready | 3.4 ns |
| `poll_irq` | `IIR` load and decode | 5.8 ns |

`benches/datapath.rs::probe_write_byte` is the `#[inline(never)]` entry for
`cargo asm`.

## Integrating

```text
cfg  = Config::pc_com()                        // or Config::for_pci_config(&pci)? / Config::fixed(..)
uart = Controller::new(PortWindow::new(ports, 0x3f8), cfg)?   // touches nothing
uart.autoconfig(hal).await?                    // PortType::Port16550A on QEMU
uart.startup(hal).await?
uart.configure(LineSettings::EIGHT_N1, 115_200, false)?
uart.set_mctrl(Mctrl { dtr: true, rts: true, ..Mctrl::NONE })
tx:  sent += uart.write_fifo(&buf[sent..])     // 0 when THRE is clear; wait_for_xmitr for a console
rx:  while let Some((byte, status)) = uart.read_byte() { .. }
irq: match uart.poll_irq() { .. }
stop: uart.shutdown()
```

For a PCI function the ports sit in the first I/O BAR `PCI_UART_OFFSET` (8)
bytes apart, `len / 8` of them (`serial_pci_guess_board()`).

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
