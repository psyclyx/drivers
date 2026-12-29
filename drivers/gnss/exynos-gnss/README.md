# Samsung Kepler GNSS

`halos-exynos-gnss` implements the SPI transport in the GS kernel's
`soc/google/gnssif_spi` directory. Handshake and IRQ handling follow
`gnss_keplerctl_device.c`. The transfer rules come from
`gnss_link_device.c`, `gnss_spi.c` and `gnss_io_device.c`.

## Integration

Supply a configured `spi::Words` engine, a chip select, mode, maximum
clock and two `gpio::Line` values. Configure AP2GNSS as an inactive
output and GNSS2AP as a level-sensitive wake source. `Config::new`
uses 32-bit words whose memory bytes appear in order on the wire.
Select `Word::Le32` for an unswapped little-endian host layout.

- With `gpio::Direction` and `gpio::Interrupt`, `configure` masks GNSS2AP
  and initializes the directions and inactive request. Start with SPI
  idle and obtain a fresh `irq_handle` on each start. Service data
  pending at attach. With parent delivery masked and synchronized use
  `IrqHandle::arm`. A returned event leaves GNSS2AP masked until serviced.
  `IrqHandle::mask` acknowledges the pin and samples the live level. Capture and
  mask GNSS2AP with the host IRQ controller and `IrqHandle::take_irq`.
  Pass the event to `Controller::on_irq`. Unmask after servicing the
  level. Recheck pending work after resume. `IrqHandle::sample` accepts
  an IRQ-side GPIO handle's physical level. Use the electrical polarity
  of the lines. The Linux driver uses raw physical GPIO values.
  Timestamp queued events with `Irq::at`. A stale or late event cannot
  satisfy a new handshake, and a level first observed after the ready
  deadline is ignored. Events timestamped through the last completion
  are stale. Sample the live level for same-tick arrivals.
- `exchange` asserts AP2GNSS, waits up to five seconds for ready
  and clocks a full-duplex message with one chip select. Zero padding
  extends the last word. The response includes the entire padded
  length. Empty writes and writes above 4096 bytes are rejected.
  `request` and `finish` split the same operation around an IRQ wait.
  They share a deadline. A short receive buffer leaves the request
  armed for a corrected `finish`.
- `receive` pulses AP2GNSS for 100 µs and clocks separate 64-byte
  blocks while the input remains asserted. Each burst ends after
  at most 2048 bytes. Supply a smaller destination to bound the time
  before a queued transmit can take priority. `receive_while` exposes
  the Linux preemption point after each complete block while data
  remains. Return false to end this burst and service a writer.
- The host holds power through the operation and honors `wake_until`
  after data arrives. Enter wake-only mode after the input drains.
  Keep the GPIO wake source armed. Release AP2GNSS with `stop` before
  powering off the adapters.

`Queue` implements `ipc::Packet` and `ipc::Stream` over a caller-owned
TX buffer, RX arena and one length per slot. It reserves space for a
reply before issuing a write. A full receive ring applies backpressure.
A short packet destination preserves the packet. Stream reads consume
prefixes and may span multiple slots. Switching back to packet reads
returns any remainder of the first slot.

Bind a queue to its running controller with `Queue::bind` before
handing it to an IPC client. Both interfaces report that generation.
For direct users the first worker pass also binds the queue. Starting
again after stop rejects old pending writes before the ready handshake.
Drain any old replies if needed and call `Queue::reset` before binding
again. This discards local data and requires explicit reconciliation
of an interrupted SPI write. Wake-only suspend and in-place recovery
preserve the generation.

Use `pump_while` to yield to a waiting writer between blocks. With
`Queue::request` the reply slot and writer remain reserved while the
host waits for GNSS2AP, with SPI and GPIO available to other clients.
Record the response via `Request::on_irq` and finish before releasing
the wake vote, or `cancel` to withdraw the unsent write. `Queue::suspend`
rejects pending writes, unread data and an active wake vote.

## Cancellation

Idle the bus after an interrupted transfer, then call `recover`.
`progress` counts only complete replies or blocks. A ready timeout
with a successful AP release leaves the controller running. Check
`state` on other errors. GPIO release can fail after the payload
was sent.

A dropped `Queue::pump` commits completed blocks to the local ring.
If the write might have reached the peer, further transfers are blocked
until `resolve_tx`. The caller chooses whether the message may safely
be replayed. Discard any incomplete peer-side message when restoring
the link. There is no implicit retransmission of an ambiguous write.

## Verification

| Tier | Coverage |
| --- | --- |
| T0 | Bare metal, wasm32, no_std, clippy and docs |
| T1 | Size checks, native layout, padding and short-read properties |
| T2 | Model checks IRQ, delayed ready, stuck input, wake, partial transfers and queue reconciliation |
| T2 | Exynos USI, two pin controllers and detached level/IRQ sampling, probe audits and 213 MMIO removal boundaries |
| SPI DMA | A padded 263-byte exchange across PL330 packets and a FIFO tail, followed by a 64-byte receive |
| T3 | Kani checks word padding, queue slot capacity and timestamp bounds |

26 native tests and three Kani harnesses. The WASI demo exercises both
directions. Criterion compiles. No benchmark numbers recorded.

| 64-bit debug future over USI and pinctrl | Bytes |
| --- | ---: |
| exchange / finish | 888 / 816 |
| receive / pump | 728 / 1,024 |

## Limits

The SPI interface transports opaque BETP bytes. On systems that
route the GNSS firmware and dump through CPIF, use the separate
[shared-memory interface](../../net/exynos-cpif) and synchronize
access with the corresponding host-provided boot or dump channel. Higher-level GNSS
protocols, navigation, firmware selection, wake policy and the user
device ABI belong to the host. The model checks framing and GPIO
ordering with synthetic data. No physical hardware validation.
