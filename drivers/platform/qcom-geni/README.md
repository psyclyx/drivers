# halos-qcom-geni

## Scope and Linux files

Programmed I/O and DMA for the Qualcomm QUPv3 serial engines on SM4350 and
SM8850. The controller supports I²C, SPI, console and high-speed UART. See the
[LineageOS kernel](https://github.com/LineageOS/android_kernel_oneplus_sm4350/tree/98a38783f42f5588bf00cd933e299aedc589bc10).

* `include/linux/msm-geni-se.h` and `drivers/platform/msm/msm-geni-se.c`
  supply the firmware and hardware fields, cancellation, packing and
  FIFO-mode setup.
* `drivers/i2c/busses/i2c-msm-geni.c` supplies the 19.2 MHz timing
  table, STOP_STRETCH, automatic transfer bounds and error sources.
* `drivers/spi/spi-msm-geni.c` supplies SPI divisors and full-duplex
  commands. One command spans header, payload and every FIFO refill.
* `drivers/tty/serial/msm_geni_serial.c` supplies console FIFO packing,
  16-fold sampling, 8N1, flow control, high-speed SE DMA and wake edges.

The SM8850 is a row of the same block, chosen with `Config::sm8850` or
`Config::sm8850_hub`. Its differences come from the OnePlus 15 kernel's
`include/linux/soc/qcom/geni-se.h`, `drivers/soc/qcom/qcom-geni-se.c` and
`drivers/i2c/busses/i2c-msm-geni.c`:

| | SM4350 | SM8850 | SM8850 I²C hub |
| --- | --- | --- | --- |
| FIFO depth | 6-bit field | 8-bit field | 16 words, no geometry registers |
| I²C counters | one table | by sequencer: `geni_i2c_clk_map` for firmware, `geni_i2c_hub_clk_map` for hardware | hardware table |
| Clock index register | yes | yes | none |
| Transfers | FIFO, SE DMA, GPI | FIFO, SE DMA, GPI | FIFO only |

`GEN_HW_FSM_I2C` in `SE_HW_PARAM_2` says which sequencer an engine has.
A hardware sequencer cannot cancel while a target holds a line low
(`do_pending_cancel`). `stop` then forces the default output, and returns
`Fault::Lines` if SDA or SCL is still low. Free the bus, then retry.

## Layout and integration

Select clocks, pin states and the SE's firmware outside the driver.
Use `Config::holi(protocol, source_hz)` and supply the matching DFS index.
Pass the mapped SE window to `Controller::new` and await `start`. The
controller checks the firmware ID before changing anything. It implements
`i2c::I2c` and `spi::Spi`, rejecting operations for the wrong protocol.
UART `put` and `read_uart` are synchronous. The cloneable `IrqHandle`
acknowledges UART IRQs. In FIFO mode each word holds one character, as
an SM4350 at 3 Mbaud never handed over a word that was filled in part.
After a cancelled future, stop and restart before reuse. Do not drop a
shared-bus vote until the hardware is idle.

## Serial port

A running FIFO controller implements `uart::Uart`. Use the direct
implementation for a fixed source. For wider baud changes, bind a
bounded clock callback with `Controller::uart_with_clock`. The callback
runs with RX stopped and RFR held inactive. Use `uart::Source::select`
to choose among platform rates, switch the clock and return its actual
frequency and index. A change must stay within two percent of the
requested baud. The caller quiesces the peer for baud changes. Restore
the last selected source before restarting an interrupted change.
Preserve secondary IRQ errors by calling `Irq::check_rx` when using
the interrupt handle. Polled reads also check those bits.

## High-speed UART

Use `uart::DmaPort` for integrated SE DMA. Pass disjoint TX, RX and
second RX mappings, the DMA environment and a baud clock callback.
The receiver publishes up to 2,048 bytes from one mapping at a time.
Use the same `uart::Uart` interface as the FIFO port. Call `service`
from the serialized worker on interrupt. Keep callbacks and GPIO
handling outside that worker's critical section.

Short reads preserve the unread tail. The other mapping accepts the next
burst. Both may contain data at a baud switch, including a partial burst
returned by CANCEL. Hold the peer quiet during the switch. The driver
keeps RFR inactive if both mappings are occupied, then restarts receive
on the first free one. Following an interrupted change, restore the
committed `source`, stop and restart. A successful forced stop discards
unread input and permits `into_buffers` to return all three mappings.

For sleep, call `suspend` after settling the link. Drain and retry on
`Invalid::Pending`. Power down only after success. For a configured
nonzero wake byte, call `wake_edge` on each falling edge of the separate
wake pin. A true result on the third edge requests resume. Mask wake
delivery, restore pins and clocks, then call `resume`. The single
reconstructed byte precedes subsequent DMA data. The
[Bluetooth test](../../bluetooth/hci-uart/tests/audit.rs) uses this path
for an in-band wake indication.

## I²C and SPI DMA

Use `DmaController` with `SeDma` for the integrated TX and RX engines,
or `Gsi::new(engine, shared)` for the external `dma::gpi::Engine`.
The latter supports firmware with the CPU FIFO disabled. The driver
selects the event route, issues explicit LOCK and UNLOCK on shared
sequencers and decodes the firmware status. Ownership changes affecting
the whole SE still require platform arbitration.

Add `.split()` to the `Gsi` of an engine marked `qcom,split-tx-dma-tre`.
On the OnePlus 15 that is every I²C engine of the wrapper at 0xac0000,
including `i2c@a8c000` with the USB switch, which is also shared. An I²C
write then goes out as one chain: its whole 16-byte units from memory,
which must be aligned to 16 bytes, and up to 15 more bytes inside one or
two descriptors (`geni_i2c_split_dma_tx_xfer`).

Supply two disjoint, nonempty DMA mappings via `dma::Payloads` and
lend the DMA environment for the life of the adapter. Overlap and
overflow return `Invalid::Mapping`. The I²C side validates all
messages against staging capacity before starting. The SPI side
fragments long messages at the smaller buffer size while holding CS.
After cancellation complete `stop` before reusing memory. This also
applies while stopping a DMA state machine. Recover the payload buffers
and external provider with `into_buffers`.

For a separate GPIO chip-select, use `spi::external::Select::port` around
a FIFO or direct SE DMA master. The controller validates the selector,
clock and byte count before asserting the GPIO, and programs and verifies
the idle clock polarity. Configure all other targets inactive. On a
failed or interrupted request retain exclusive ownership until both the
master and GPIO selector have recovered. GPI transfers own their clock
setup and firmware locks, so they use the GPI select field directly.

## Verification

| Component | Evidence |
| --- | --- |
| Clocks, command and FIFO fields | T1 property tests and T3 Kani harnesses in `proofs.rs` |
| Controller and protocol service | T2 `halos-qcom-geni-model` with I²C targets, SPI loopback and UART input, including NACK, lost arbitration, short transfer, stall and failed CANCEL |
| Audits | Both probe auditors and removal at each of 77 SPI, 62 I²C and 59 UART accesses through handoff, transfer and stop |
| External GPIO select | Two tests cover preflight, idle polarity and release over 90 removal points. The DMA test holds one GPIO assertion across all three fragments |
| Serial port | Five tests include rate selection, manual flow, clock changes, cancellation, FIFO errors and removal at all 86 accesses |
| High-speed UART | Eleven tests and two Kani harnesses cover mixed reads and writes, retained input, IRQs, CTS stalls, mapping faults, two clock interruption boundaries, wake and removal at all 253 accesses |
| SM8850 | Five tests cover 64-word FIFOs, both timing tables, a held line, the hub and removal at every access of a stalled transfer. One Kani harness checks the counters |

Debug DMA UART futures over `ZeroMmio` and `NopHal` on x86-64 are
640 bytes for start, 688 for a line change, 632 for suspend and stop
and 648 for resume. All are Send.

The FIFO path has sixteen tests and four Kani harnesses. Debug x86-64 futures over
`PresetMmio` and `NopHal` are 576 bytes for start, 1056 for SPI write
and 1064 for I²C write/read. A fixed-source `set_line` takes 680 bytes.
All are Send. Criterion builds clock and
RX-level probes. The model example is `qcom_geni_wasm_demo`.

The DMA tests check a GPI-backed SPI message with four fragments,
shared I²C with repeated START, direct transfers, arbitration loss,
NACK, short transfers, lost reset interrupts and cancellation. Split
writes of 1 to 48 bytes are checked descriptor by descriptor and on the
wire, a NACK inside one recovers, and an unaligned mapping is refused. The
USB switch's driver runs on this path in
[its own tests](../../usb/wcd939x-usbss/tests/bus.rs). The
integrated-mode removal audits cover 80 I²C and 82 SPI accesses. The
external mode is tested through the GPI provider and its device model.
On debug x86-64 the Send futures for integrated DMA measure 672 bytes
for start, 632 for stop and 1040 for I²C send. The corresponding GPI
sizes are 504 for start, 632 for stop and 1096 for SPI write.

## Known gaps

The caller loads firmware, votes for interconnect bandwidth and
coordinates shared resource ownership. No ten-bit I²C,
address-only transfers or UART formats beyond 8N1. No on-phone or T4
verification: the SM8850 rows are model-only.

On the SM8850 there is no 3.4 MHz high-speed mode, no `do_reg68_war_for_rtl_se`
stretch workaround, no I3C, and no QSPI or Q2SPI engine modes. Firmware
loading stays with the caller there too.
