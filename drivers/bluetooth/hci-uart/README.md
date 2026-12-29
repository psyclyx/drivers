# halos-hci-uart (`hci_uart`)

Bluetooth H:4 serial transport for `bt_hci`, including Broadcom PatchRAM,
Nitrous GPIO controls, WCN3990 firmware setup and Qualcomm in-band sleep.
The runtime dependencies are `bt-hci`, `uart`, `gpio` and `hw`.

## Scope and sources

| Linux source | Implementation |
|---|---|
| `drivers/bluetooth/hci_h4.c`, `hci_serdev.c` | Incremental events, ACL, SCO and ISO over partial FIFOs, packet boundary recovery, nonblocking TX with backpressure |
| `hci_bcm.c` and `btbcm.{c,h}` | Local identity and feature probes, HCD preflight and download, line and clock change, PCM setup, sleep pins, address verification, diagnostic framing |
| `bluetooth/broadcom/nitrous.c` | Enable and latch timing, host-wake edge sampling and hold, device-wake idle delay, bounded time-sync FIFO |
| `btpower.c`, `hci_qca.c` | Shared regulator votes, retention, optional enable and status pins, power pulses, rate transition, independent TX and RX clock votes, wake retries |
| `btqca.{c,h}` | EDL version, patch and NVM formats, combined FM images, 243-byte segments, final-event policy, device address provisioning |

`wire` owns formats, `ctrl` owns setup, `bcm` and `qca` own their
respective silicon operations. `transport` exposes a borrowed HCI port
and coordinates `ibs` with timer, RX and TX service. Power controllers
do not own the transport.

## Integration and ownership

1. Configure pin directions, mux, wake sources and clocks. Start a
   `uart::Uart` with 8N1 framing. Choose `Config::linux(line)` and
   give `Controller::new` separate receive and transmit slices. Receive
   needs at least 257 bytes. Transmit needs at least five. For 1024-byte
   ACL payloads use 1028 and 1029 respectively. ISO payloads may require
   more. The command slot is internal.
2. For plain H:4, power the device and call `start`. For Broadcom, call
   `bcm::Power::claim` after selecting GPIO mode. This masks host wake
   and optional timestamp inputs, deasserts the outputs and initializes
   the Nitrous BLE latch. Call `start`, `probe_bcm` and `load_bcm` with
   an optional authenticated `Hcd`. Use `Pins::sleep_mode` for matching
   polarities. After startup `arm` enables both edges of HOST_WAKE and
   timestamp assertions, then samples the initial host level.
   For WCN3990, select GPIO mode and use `qca::Power::claim` to
   configure optional enable and SW_CTRL lines. Both families need
   push-pull outputs with reliable immediate readback.
   Supply a bounded vote callback to `qca::Power::start`
   that commits a change on success and preserves the previous vote
   on explicit rejection. `Level::demand` builds physical constraints
   for a dedicated `regulator::demand::Consumer`. Retention drops the
   voltage floor and load while keeping enable and any voltage ceiling.
   Use idempotent replacements, since a cancelled request may already
   have reached the provider. Recover that provider, then retry retention
   in either direction or stop. The UART needs manual RTS and clock
   sources for 2400, 115200 and the working rate. Ensure an empty RX
   FIFO before `probe_qca`. Select a matched `Patch` and writable NVM
   copy by revision. Call `Nvm::prepare` and `load_qca`. `Firmware::Rom`
   also supports operation without patching or sleep.
3. Check `Detected` before discovery. Supply its quirks to
   `bt_hci::Config::with_quirks`. Provide the authorized public address
   at setup if the factory value is a placeholder. Keep board files,
   pin assignments, power levels and external-clock arbitration in the
   caller.
4. Use `Controller::port` and `bt_hci::Link` for HCI initialization,
   connections, traffic and shutdown. Enable the physical wake provider
   via `bcm::Power::wake` when using Broadcom sleep. For data, supply
   a reader that synchronizes and copies a mapped segment, including
   its HCI header. An accepted frame owns its token until `take_sent`.
   A completion marks transfer to the UART. HCI controller credits
   still depend on the controller's packet-completion events.
5. Poll `recv` on UART RX and at `Port::deadline`. Service TX-only
   interrupts with `service_tx`. A poll can consume an IBS control or
   a partial packet without returning an HCI frame. Forward sampled
   host-wake and time-sync edges to `Power::on_irq` in order. Obtain
   a fresh `irq_handle` after every start, arm or mask. Samples from a
   prior session or older than that input's last event are rejected.
   Inspect `Irq::event` to read the captured `bcm::Event`. Timestamp
   detached events at capture, acknowledge the corresponding pin only
   and complete the parent interrupt. Respect `hold_until` even for a
   pulse that ended before the level sample. Gate
   clocks only after all votes release and the serial transmitter is
   idle. For an externally consumed wake byte, use `wake_indication`.
6. Quiesce submissions and call `suspend` with a final receive handler.
   On Nitrous, serialize with the top half after the RTS transition,
   drain queued edges and call `check_host`. Resume immediately on a
   wake race. Keep the parent available for wake, then mask it and
   synchronize handlers before `Power::mask` and `stop`.
   Retention votes may then be reduced. Restore resources before
   `resume`, including after an interrupted suspend. Close HCI before
   `Power::stop`. On aborted setup or fatal serial failure, isolate
   the radio, stop or unwind power and call `after_reset` following
   a physical reset. Collect cancelled payload tokens before reuse.

## Verification

| Area | Tier | Coverage |
|---|---|---|
| Whole crate | T0 | no_std, forbidden unsafe code, clippy, docs, bare metal and wasm32 |
| Framing, image and sleep invariants | T3 / T1 | Seven Kani harnesses, ten wire tests including four properties |
| Firmware | T2 | Nine tests covering speed, vendor status, exact segment multiples, address policy, setup cancellation and deadlines |
| Transport | T2 | Nine tests covering split packets, completions, removal, retransmission and ACL round trips through the host core |
| Power | T1 / T2 | Fifteen tests covering latch timing, failed output readback, status, retention order, 36 interrupted changes, timestamp IRQs, sleep and host-wake races including an event ordering property |
| Integration | T2 | Serial and GPIO stack, in-band wake over DMA, fence and sync audits, plus removal at 818 USI and pinctrl accesses, 521 GENI FIFO and TLMM accesses and 801 GENI DMA and TLMM accesses |
| Future placement | T1 | One Send test |

`hci_uart_wasm_demo` initializes a synthetic PatchRAM radio, brings
up the HCI stack, connects and disconnects in Wasmtime. Debug futures
on x86-64 with `NopHal` measured 48 bytes for plain start, 648 and 800
for Broadcom probe and load, 488 and 856 for Qualcomm probe and load,
552, 168 and 488 for Qualcomm power-up, retention and shutdown, 296 for suspend, 152
for resume and 336 for close. The criterion benchmark compiles. No
timings recorded.

Miri covered both serial stacks and the in-band wake test. The quadratic removal
sweep ran natively.

## Known gaps

The host authenticates images, supplies resource policy, handles RF
coexistence and owns UART interrupt routing. No H:5, ISO scheduling,
firmware crash-dump collection, live controller tracing, USB Bluetooth
or alternate proprietary loaders. The transport recognizes Broadcom
diagnostic frames and discards them during normal HCI service. Direct
wire clients can inspect complete diagnostics with `Decoder`. The
model checks protocol, power and ordering with synthetic firmware.
No physical radio or external firmware has been exercised.
