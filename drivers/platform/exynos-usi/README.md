# halos-exynos-usi

## Scope and Linux files

Google Tensor G4 USIv2 SPI, HSI2C and UART. Register definitions and sequences come from
[LineageOS Google modules](https://github.com/LineageOS/android_kernel_google_gs-6.1_google-modules/tree/25a95e4a29816368c4877c42d7c6865a75236164/soc/gs/drivers)
under `soc/gs/drivers/`.

* `i2c/busses/i2c-exynos5.c` supplies standard, fast and fast-plus
  timing fields, automatic combined transfers and trailing-read handling.
* [spi/spi-s3c64xx.c](https://github.com/LineageOS/android_kernel_google_gs-6.1_google-modules/blob/25a95e4a29816368c4877c42d7c6865a75236164/soc/gs/drivers/spi/spi-s3c64xx.c)
  supplies manual CS, FIFO widths, byte swapping, packet counts, DMA
  setup, clock feedback and timing bounds.
* `tty/serial/exynos_tty.c` and `include/linux/serial_s3c.h` supply
  8N1 line setup, fractional baud selection, UART data and interrupts.

## Layout and integration

Enable clocks and configure pinctrl before `start`. Supply the actual
ipclk to `Config::zumapro` along with the intended protocol, client
clock, native chip select and timing. For SPI the source runs at four
times the target clock. Apply `select` with the SYSREG
window and DT offset only for ports with a mux. Each `Controller`
owns one window and one selected mode. The UART `IrqHandle` reads
and acknowledges, leaving the data and errors for the owner. Keep
HSI2C masked at the interrupt controller during polling. Stop before
releasing resources or reselecting the port.

For multi-byte words, use `spi::Words::transfer_words` with a format
matching the buffer's byte order. The controller sets both channel and
FIFO widths, enables byte swapping on the transmit and receive paths
for big-endian buffers, then restores byte mode. Each PIO packet holds
up to 64 bytes. The word count register and receive FIFO byte level
are tracked independently. A full-width all-ones value is checked
against the status register before declaring the device gone.

Where a port has dedicated DMA requests, wrap it in `DmaController`.
Pass the DMA-visible register base, separate TX and RX leases from a
`dma::Finite` provider such as PL330, two disjoint four-byte-aligned
`dma::Payloads` mappings, and the DMA HAL. Use one timebase for the
provider and the SPI owner. Configure request routing and memory
isolation before `start`. Each packet fits both buffers and at most
65,535 words. Packets of up to 64 bytes use the FIFO. Larger packets
use four-beat bursts if the word count permits, single beats otherwise.
Chip select stays asserted across packet and direction changes.
Zero-filled reads can run RX alone. Other fills use both channels.
The TX-only path waits for the serializer after DMA completes.

After cancellation call `stop` before reusing the bus or mappings.
Both channels get a stop attempt even if one fails. Retain the owner
and retry on failure. Use `into_buffers` after a successful stop or
external isolation of the DMA master on permanent device loss.
Ports without DMA routing use `Controller` directly.

For a clockless boot strap, `spi::Select::set_cs` drives and checks
the SPI slave select with SCK idle. The owner remains in `Selected`
until release and rejects intervening transfers. Stop also releases CS.

For a manually selected client with its own external line, wrap the
controller in `spi::external::Select::port`. The GPIO setup delay adds
to `Protocol::Spi::setup`. Set the latter to zero when all setup is
external. The adapter establishes idle SCK polarity before asserting CS.

When sharing one native line with a GPIO-selected client, use
`controller.secondary(cs)` for the additional client, then wrap that
idle borrow in `spi::external::Select::port`. Both FIFO and DMA support
this mode. The external output supplies all setup and hold timing. The
USI keeps the manual signal inactive, programs AUTO plus NSC_CNT_2 and
restores manual inactive with readback after the message. Both clients
use the same input clock and feedback delay. The model routes this
mode to a separate target with `UsiModel::external_cs`. Keep the port
reserved until the GPIO is released. After cancellation, stop and idle
the master first, then use `spi::external::Select::release`.

The running UART implements `uart::Uart` for byte-oriented clients.
`set_line` waits for TX idle and changes the fractional divisor under
manual RTS hold, keeping the FIFOs intact. Keep the peer quiescent.
The adapter rejects rates outside two percent of the request and reports
the UERSTAT field on a character fault. Use `get` directly when both
the byte and its error bits are needed.

## Verification

| Component | Evidence |
| --- | --- |
| UART divisor, automatic transfer and I²C timing | T1 properties and T3 clock timing, UART and field proofs |
| Port owner and data | T2 `halos-exynos-usi-model`, UART, multi-packet SPI, I²C combined messages, trailing bytes, NACK, overflow and timeout recovery |
| Audits | Fence and sync audits plus removal at each of 174 SPI, 116 I²C and 18 UART accesses |
| Serial port | Three tests include live settings, per-byte errors and removal at all 33 accesses |
| Clockless CS | Two tests cover hold, exclusive use, release, stop and removal at all 21 accesses |
| Secondary GPIO CS | Three tests cover alternating native and secondary traffic, width, cancellation, PL330 DMA, recovery and removal at all 193 accesses |
| Wide SPI | Six tests cover endianness, cancellation, errors, word counts, all-ones data and removal at 90 accesses |
| SPI DMA | Ten tests exercise the PL330 interpreter, split messages, recovery, cancellation, retained leases and all 156 removal points |

Thirty-four tests and five Kani harnesses. The Send tests measure debug
x86-64 futures of 168 bytes for start, 592 for SPI write, 504 for `transfer_words` and 632 for
I²C write/read. UART `set_line` takes 424 bytes. With the DMA test bank,
start, `transfer_words` and stop measure 192, 744 and 256 bytes.
With PL330 the last two measure 1,248 and 784 bytes. The benchmark
builds a UART FIFO probe and an
automatic transfer word. The WASI demo reads an EEPROM across a FIFO
boundary.

## Known gaps

No I²C or UART DMA, GPIO recovery, ten-bit addressing, high-speed I²C above
1 MHz or UART formats beyond 8N1. SPI implements the native or
externally routed line. Where multiple targets use GPIO CS the caller
must route those lines and preserve exclusive ownership. The caller
also handles AoC bus negotiation. Model verification only.
