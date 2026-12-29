# halos-uart

A no_std, allocation-free serial port boundary for 8N1 clients. See
[the crate documentation](src/lib.rs) and Linux
`include/linux/serdev.h` and `drivers/tty/serdev/core.c`.

## API and integration

1. The host supplies the running port, pinmux, clock authority and
   interrupt scheduling. Call `Uart::set_line` when the peer is
   quiescent. `Flow::RtsCts` enables handshaking. `Hold` and `Ready`
   ignore CTS and drive RTS inactive and active respectively.
2. `Uart::read` and `write` make synchronous partial progress. A zero
   count means empty input or output backpressure. `tx_idle` also checks
   the shifter. Service both directions during normal packet traffic.
3. For finite setup traffic, retain a `Transfer` until `poll` reports
   completion. Alternatively supply a deadline to `finish`. A timeout
   or cancelled future preserves the byte cursor. Resume by calling
   `finish` again if the link is intact. A UART error may leave an
   unknown prefix in flight, so follow the provider's recovery procedure.
4. `drain` waits for physical transmit completion. Host code owns port
   teardown. The controller adapters in `halos-exynos-usi` and
   `halos-qcom-geni` work directly with the trait.

## Verification

| Coverage | Evidence |
| --- | --- |
| Interface | T0 no_std, wasm32, bare metal, docs and clippy |
| Rate and wire-time arithmetic | T1 property over the entire u32 domain and T3 exact match proof |
| Incremental transfers | T1 randomized FIFO loopback and T3 checked two-step cursor proof |
| Handshake, timeout and retry, errors and removal | T2 tests over `halos-uart-model` |

Six tests, including two properties, pass natively and under Miri with
four property cases. Two Kani harnesses pass. The WASI example
`uart_wasm_demo` exercises partial loopback at a selected baud rate.

## Scope

The interface is byte oriented and supports one exclusive owner.
Port startup, line-specific error details, precise baud limits, DMA,
interrupt and modem-control pins beyond RTS/CTS belong to adapters.
The model traces serial bytes, FIFO limits, CTS and line changes. It
does not simulate clock drift or actual electrical timing.
