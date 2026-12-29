# halos-spi

## Scope and ownership

The full-duplex message subset of Linux `include/linux/spi/spi.h` and
`drivers/spi/spi.c` (`spi_message`, `spi_transfer`, one active-low
chip select per message). The caller owns the controller. A client
records a maximum clock frequency, mode and CS index. The adapter sees
the entire scatter list before asserting CS.

A `Cursor` has independent RX and TX positions over disjoint borrowed
buffers. Every output earns exactly one input, even if that input will
be discarded. This lets a controller queue a whole FIFO while keeping
partial headers and trailing bytes out of temporary buffers. No
allocation or unsafe code. Both `halos-qcom-geni` and `halos-exynos-usi`
implement `Spi`. Each adapter owns reset, timeout and recovery.

`Words` is an optional extension for 16- and 32-bit words. Each phase
must be an integral number of words. Buffers contain integers in the
specified byte order. A `Be32` word clocks the bytes in slice order.
A `Le32` word clocks the same four bytes in reverse order. Clocking
is always most significant bit first. Use `WordCursor` for numeric
shift-register values or its `output_le` and `input_le` methods when
the controller swaps FIFO bytes in hardware. Exynos USI implements
this extension.

An adapter may also implement `Select` to hold CS across a boot strap,
reset or wakeup interval with SCK idle. The host retains exclusive use
through release. A cancelled sequence requires explicit release or
controller recovery before the next transfer.

## External selection

For an independently controlled output, keep one `external::Select`
for the line and initialize the GPIO inactive. Supply the client's
index and minimum setup and hold delays in `external::Config`.
`select.port(&mut master, |on| line.write(&mut bank, on))` exposes a
temporary `Spi` and clockless `Select` adapter. It implements `Words`
when the master does. The controller's `external::Preflight` validates
settings and establishes idle clock polarity before the GPIO changes.
The pin brackets the entire scatter list, including FIFO and DMA splits.
Host wiring must isolate other targets during internal select activity.
Use the secondary view on a shared Exynos USI port.

Keep the parent bus and GPIO reserved until `state() == State::Idle`.
On cancellation, quiesce the controller, then call
`select.release(h, |on| line.write(&mut bank, on)).await` to observe
the hold interval and retry an unconfirmed release. The adapter also
attempts release on errors. A failed release can follow a completed
message. Check the peripheral before retrying.

## Verification

| Component | Evidence |
| --- | --- |
| Cursor | T1 randomized message lengths, fill bytes, FIFO depths and unequal-buffer rejection. T3 Kani checks byte and word correspondence and byte order |
| Bus | Ideal controller in `halos-spi-model`, byte faults and removal. Targets also run behind the GENI and USI register models |
| External CS | T1 randomized phase alignment and delays, T2 clockless control, cancellation at setup, data and hold, release errors and disconnection, T3 release obligation |

Twelve tests and four Kani harnesses. On x86-64 debug builds the external
transfer future with a delayed host uses 232 bytes and explicit release
uses 120 bytes. Both are Send. See the controller READMEs for MMIO audits.

## Known gaps

The interface covers MSB-first 8-, 16- and 32-bit words, modes 0–3, one speed
and single-lane full duplex. No intermediate CS toggles, memory-mapped
flash operations or DMA mapping. The ideal controller samples one byte
at a time and does not simulate electrical timing.
