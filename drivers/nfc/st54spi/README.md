# halos-st54spi

ST54 transport and power sequencing, following
[st54spi.c](https://github.com/LineageOS/android_kernel_google_gs-6.1_google-modules/blob/25a95e4a29816368c4877c42d7c6865a75236164/nfc/ese/st54spi.c)
and the AOSP
[Thales GTO HAL](https://android.googlesource.com/platform/hardware/st/secure_element2/+/70c8003e8f365e905db73894bc69b5298b4ffb89/secure_element/esehal/src/)
(`libse-gto.c`, `iso7816_t1.c` and `transport.c`).

## Physical endpoint

The host supplies the SPI client, clocks, pin polarity and power variant.
`Controller` supports raw eight-bit read, write, duplex and multi-phase
operations with independent transmit and receive limits. One message
uses one chip-select assertion.

Provide a `Pins` implementation or use `GpioPins` to connect GPIO and
pin mux operations. ST54L parks MOSI between output messages. ST54J
combo pulses reset. Dedicated ST54J uses the reset line as power enable.
Externally powered parts need neither pin. For a cold start
`GpioPins::prepare` initializes pre-muxed control lines after acquiring
power and reset ownership. Calls interrupted during a reset or enable
hold retain that deadline. Before retrying a raw stop use `settle`.
`recover` also waits for it.

When the GPIO chip select shares a pin bank with MOSI, supply a
push-pull output configured inactive with immediate level readback.
Keep one `spi::external::Select` and call `pins.selected(&mut select, cs)`.
Lend that binding for raw messages or the GTO link. This borrows the
same pin bank in sequence for MOSI routing, select, verified release and
parking. Use `gpio::output::Pair` to route controls in other banks.
After cancellation or an unconfirmed release, quiesce the master and call
`Selected::release` before recovering the card. The package and bank
must remain exclusive during these operations.

On shared modules hold one `nfc::Package` for the NFC controller and
the element. Select the electrical reset domain, claim `Endpoint::Element`
before enabling power and use `Controller::shared` or `t1::Card::shared`
for every operation. An interrupted reset retains its exclusive claim
through recovery. `stop` releases the element and returns whether another
interface needs the common supply. Disable any contactless route before
claiming direct element access. A dedicated raw endpoint can also use
`Release::Retain` to keep a power request during an external handoff.

## GTO client

`t1::Card` owns the physical endpoint. Lend it the host, pins and a
259-byte `t1::Buffer`. `start` sequences power, issues a GTO warm reset,
checks the TS-less ATR when present, adopts the advertised card field
size and negotiates the host limit. `handoff` assumes a prepared chip
with known card limit and establishes fresh sequence numbers. `resync`
renegotiates without resetting applications. `warm_reset` requires an
idle physical transport.

`exchange` accepts one encoded short or extended command APDU. Expect
a borrowed `iso7816::Response` including status. The driver chains in
both directions, checks sequence and checksum, bounds extension and
retry requests, honors peer IFS and aborts, and drains a reply longer
than the destination. `Invalid::Response(n)` then gives the required
total length. The link remains ready. A card resynchronization request
also leaves the link ready after successful renegotiation, with
`Fault::Resynchronized` signaling an unknown APDU result.

Resolve uncertain completion before initiating further application
work. A timeout or damaged reply prompts a receive block. Sending
application data again requires a valid peer request for the same
outstanding sequence. No APDU is automatically restarted. `progress`
counts confirmed bytes only. After cancellation, first idle the master
and release chip select, then `recover`. Reestablish the upper-layer
session after reset. All-ones SPI alone cannot distinguish disconnect
from valid data. The host owns access control, logical channels,
applications, status handling, operating-system interfaces and clearing
payload buffers. Keep production SPI data out of diagnostics.

## Verification

| [T1 properties](tests/session.rs) | [T2 model tests](tests/) | [T3 Kani proofs](src/proofs.rs) |
| --- | --- | --- |
| Transfer counts | Chip select and SPI exchanges | Pin identity and transfer extents |

32 tests cover directional limits, all five power modes, GPIO inversion,
failure and cancellation, shared supply ownership, LRC and CRC, short
and extended APDUs, negotiation, malformed blocks, retransmission,
extensions, abort, resynchronization and recovery. Exynos USI removal
sweeps cover 31 register accesses for a raw message and 209 through a
full GTO reset and APDU, plus 185 SPI and GPIO accesses on a shared
pin bank. A three-bank fixture checks select and MOSI levels for every
byte of a chained GTO transfer using USI and executable PL330 programs.
It interrupts a setup delay before recovering the shared link. The
WASI example exercises the GTO protocol.
Five Kani proofs cover count overflow, pin presence, block limits,
transmit windows and retries. On x86-64 debug builds raw start, enable
pulse, write and recover futures are 304, 208, 760 and 360 bytes.
GTO start, exchange and recover use 1,192, 1,288 and 1,192 bytes.
The GPIO-selected exchange and release use 1,408 and 160 bytes.
The message count benchmark is compile-only.

The model checks protocol behavior with synthetic APDUs and scripted
application replies. It contains no secure-element firmware. Verify
pin timing, the selected ATR and checksum convention, protocol support
and device transactions on hardware.
