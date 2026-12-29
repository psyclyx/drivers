# halos-pl011

A pure, verified, `no_std` driver for the Arm PrimeCell PL011 UART and its
ST Microelectronics, NVIDIA and SBSA relatives. It is the hardware
knowledge of Linux `drivers/tty/serial/amba-pl011.c` and
`include/linux/amba/serial.h` without the kernel: no `uart_port`, no tty
layer, no DMA engine, no console registration. No allocation, no locks, no
atomics, no `unsafe`.

Builds for `wasm32-unknown-unknown` and `x86_64-unknown-none`; runs against
the model under `wasmtime`
(`drivers/serial/pl011/model/examples/pl011_wasm_demo.rs`) and on QEMU's
second virt UART (`boot-qemu` scenario `pl011_loopback`).

## Scope

| Implemented | Where |
|-------------|-------|
| The register map with `UART01x_*`/`UART011_*` names and every bit field, the ST split `LCRH` offsets | `regs.rs` |
| `pl011_set_termios`'s divisor arithmetic (`DIV_ROUND_CLOSEST` of 4·clk or 8·clk, the ST oversampling adjustment above 3 Mbaud, `IBRD`/`FBRD` split, the effective rate), the line-control word (`tty_get_frame_size`), the receive data word with its error flags | `wire/` |
| The data path: `put`/`get`, FIFO flags, `pl011_int`'s status read and acknowledge with classification (`IrqEvents`) | `io.rs`, `ctrl.rs` |
| `Config::for_amba_checked(AmbaId::identify(&regs)?, uartclk)` (`amba_read_periphid`: an id register reading all ones is `Gone`, any other non-PL011 page `Unsupported::NotPl011`, through `hw::AmbaVocab`; `Config::for_amba(id)` for a firmware-supplied id); | `pl011_ids[]` (Arm, ST, NVIDIA; the ZTE layout recognised and refused), `struct vendor_data` (FIFO depth by revision, `ifls`, `cts_event_workaround`, `oversampling`, `always_enabled`, `fixed_options`), the SBSA generic UART | `quirks.rs` |
| `Port`: `pl011_hwinit`, `pl011_startup` (IFLS, CR preserving RTS/DTR, RX interrupts), `pl011_set_termios` (divisors, then `LCRH`, then `CR`; the ST ten-dummy-write delay), `pl011_enable_interrupts`, start/stop TX/RX, modem status, `pl011_set_mctrl` (DTR, RTS, OUT1, OUT2, loopback), break, `pl011_disable_interrupts`, `pl011_shutdown`, the console's drain wait | `ctrl.rs` |

### Linux files covered

* `drivers/tty/serial/amba-pl011.c`: `pl011_ids[]`, `vendor_arm`/`vendor_st`/`vendor_nvidia`/`vendor_sbsa`, `get_fifosize_*`, `pl011_read`/`pl011_write` register mapping, `pl011_hwinit`, `pl011_startup`, `pl011_enable_interrupts`, `pl011_disable_interrupts`, `pl011_shutdown`, `pl011_disable_uart`, `pl011_set_termios`, `pl011_write_lcr_h`, `pl011_int`, `pl011_fifo_to_tty` (flag decoding), `pl011_tx_char`, `pl011_start_tx`/`stop_tx`/`stop_rx`/`unthrottle_rx`/`enable_ms`, `pl011_set_mctrl`, `pl011_break_ctl`, `pl011_console_write` (drain).
* `include/linux/amba/serial.h` for every name and bit; `drivers/tty/tty_baudrate.c` `baud_table[]` (in the proofs).

## Layout and ownership

One `Port<M: Mmio>` per UART. `put`, `get`, the flag reads and the
interrupt acknowledge take `&self` (a console can live in a `static`); the
interrupt-mask and line-setting methods take `&mut self` (Linux's
`uap->im`). Bytes never pass through a buffer here. Only `flush` waits, a labelled
`hw::wait::bit` bounded by `Timeouts::tx_drain` (a `Bound`: 1 s, polled
every 10 µs), so a missed drain is an `Event::Waited` with the last `FR`
value and no log line. Errors are `hw::Error` over an `errors!`
vocabulary: `Timeout { waiting_for: TxDrain }`, `Gone`,
`Invalid(Baud | NoClock)`, `Unsupported(NotPl011 | ZteLayout |
FixedOptions | AlwaysEnabled)`. The crate never logs.

The interrupt context is an `IrqHandle<M>` (`Port::irq_handle`, `M:
Clone`): the register handle and the vendor's CTS-workaround flag. Its
`take_irq(&self) -> IrqEvents` reads `MIS`, acknowledges and classifies
(one pass of `pl011_int`) with no `hal` and no driver state, so it runs
beside a control path holding `&mut Port`; `Port::take_irq(&self)` is the
same for a caller that shares the port. Linux computes the status as
`RIS & uap->im`; `MIS` is the cell's `RIS & IMSC`, and `IMSC` is what the
driver last wrote from `im`, so the result is the same without the state.
`regs::PL011` is the `hw::regs!` map (every row `unordered`: the UART
publishes no memory); the model and the harness's aarch64 console take
their offsets from it.

Control future size (`tests/send.rs`, `Send` when the register type is
`Send + Sync`): `flush` 376 bytes.

`set_mctrl` takes an `Mctrl { dtr, rts, out1, out2, loopback }` (Linux's
`TIOCM_*` set) rather than five booleans.

The model (`drivers/serial/pl011/model`) is a PL011 with FIFOs, baud-timed
transmit and the receive timeout under virtual time, every interrupt
source, modem inputs (`Modem`), loopback, the ARM and ST variants, and
faults (a stuck transmitter, a vanished cell).

## Verification

| Component | Tier | How |
|-----------|------|-----|
| `wire::baud` | T3 / T1 | Kani `divisor_split_roundtrip` (every quotient: the `IBRD`/`FBRD` split and its overflow exactly); proptest `divisor_roundtrip_and_accuracy` over arbitrary clocks and rates (accepted exactly when Linux's checks pass; error ≤ half a quotient step plus the rounding of the reported rate). The rounding bound is not a Kani harness: with a symbolic clock or rate it is a 64-bit division equivalence CBMC did not finish in 40 minutes |
| `wire::line`, receive word, IFLS/IRQ sets | T3 | Kani `line_control_roundtrip` (every setting; any word decodes and re-encodes with `BRK` cleared, and `EPS`/`SPS` don't-care when parity is off), `rx_byte_decode`, `irq_sets_and_ifls` |
| `Port` | T2 | scenario tests against the model: attach reads only and identifies; `pl011_startup` and `pl011_shutdown` register sequences; `set_termios` writes divisors, then `LCRH`, then `CR`; transmit in order at the programmed rate and drain; receive with trigger level, timeout and error flags; hold reception back and resume it; the ST split `LCRH` and CTS workaround; SBSA fixed options; faults (stuck transmitter times out the flush, not a PL011 / ZTE, vanished cell); proptests `baud_is_reproduced_by_the_divisors` (the model's bit time from the registers) and `bytes_roundtrip` |
| Audits (`tests/audit.rs`) | T2 | `probe::audit::fences` and `audit::sync` clean over bring-up, loopback I/O, an interrupt, the drain and shutdown for the ARM r1, ARM r3 and ST cells; surprise removal (`probe::fault::GoneAfter`) after every access of attach + `pl011_startup` + 115200 8N1 + two bytes + drain: `Gone` or the intact result; a cell gone during the PeriphID read is `Gone` from `AmbaId::identify(&regs)?` (never "not a PL011", never a garbage id). Finding fixed (regression test in `tests/faults.rs`): `take_irq` on a departed cell read `MIS` as every interrupt pending and claimed it on each pass; all ones (reserved bits 31:11 set) is now no interrupt (`IRQ_NONE`) |
| Whole stack | T2+ | `pl011_wasm_demo` under `wasmtime`; `boot-qemu` `pl011_loopback` on QEMU 11.1.2's second virt UART: PrimeCell id `0x00141011`, startup, 115200 8N1 from the 24 MHz clock (115246 actual), internal loopback, 64 bytes out and back error-free, drain, shutdown |

`scripts/kani.sh -p halos-pl011`: 4 harnesses. 26 driver tests (8 unit, 12
scenario/fault, 3 audit, 2 property, 1 `Send`) and 3 in the model (22 → 26
in cohesion pass 4).

## Performance

Measured before cohesion pass 4 and not re-run since.

`cargo bench -p halos-pl011` (criterion, `ArrayMmio` registers, x86_64,
release; host busy with other builds):

| Operation | Time |
|-----------|------|
| `put` (FR load, DR store) | 1.36 ns |
| `get` (FR load, DR load, flag decode) | 1.57 ns |
| `tx_empty` | 0.64 ns |
| `take_irq`, RX pending (MIS load, ICR store, classify) | 1.14 ns |
| `take_irq`, nothing pending | 0.45 ns |
| `Divisor::for_baud` | 4.91 ns |

## Known gaps

* No DMA (`pl011_dma_*`), no RS-485 (`pl011_rs485_config` and its
  timers), no `sysrq`/console registration, no earlycon.
* The ZTE register layout (`pl011_zte_offsets`) is recognised and refused.
* The synchronous control steps (`startup`, `set_line`, `shutdown`) cannot
  fail: on a departed cell they write into nothing, and the next `flush`
  (or `Port::new`) reports `Gone`, as Linux's do not check either.
* The divisor's rounding bound is property-tested, not Kani-proven (see
  Verification).
