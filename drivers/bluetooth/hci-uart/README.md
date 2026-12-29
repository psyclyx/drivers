# halos-hci-uart (`hci_uart`)

Bluetooth H:4 serial transport for `bt_hci`, including Broadcom PatchRAM,
Nitrous GPIO controls, Qualcomm firmware setup and in-band sleep. The
Qualcomm radios are WCN3990, WCN7850 and its successor WCN786x (Peach),
whose setup was [read off the stock library](#wcn786x-from-the-stock-library).
Model-only: none of it has run on hardware.
The runtime dependencies are `bt-hci`, `uart`, `gpio` and `hw`.

## Scope and sources

| Linux source | Implementation |
|---|---|
| `drivers/bluetooth/hci_h4.c`, `hci_serdev.c` | Incremental events, ACL, SCO and ISO over partial FIFOs, packet boundary recovery, nonblocking TX with backpressure |
| `hci_bcm.c` and `btbcm.{c,h}` | Local identity and feature probes, HCD preflight and download, line and clock change, PCM setup, sleep pins, address verification, diagnostic framing |
| `bluetooth/broadcom/nitrous.c` | Enable and latch timing, host-wake edge sampling and hold, device-wake idle delay, bounded time-sync FIFO |
| `btpower.c`, `hci_qca.c` | Shared regulator votes, retention, optional enable and status pins, power pulses, rate transition, independent TX and RX clock votes, wake retries |
| `btqca.{c,h}` | EDL version, patch and NVM formats, combined FM images, 243-byte segments, final-event policy, device address provisioning |
| `hci_qca.c`, `btqca.c` for `QCA_WCN7850` | Answers in command completions, speed change without an answer, streamed patch, board ID and NVM choice, log switch, firmware label, shutdown command |

| none. Stock `android.hardware.bluetooth@1.0-impl-qti.so` of CPH2745 17.0.2.301, read statically | WCN786x: peripheral and security core, start of Bluetooth, ELF patches, speed answers, NVM tags, stop sequence |

`wire` owns formats, `ctrl` owns setup, `bcm` and `qca` own their
respective silicon operations. WCN7850 and WCN786x are revisions of the
same protocol, so they extend `qca` instead of getting a crate. Their path
(`Chip`, `probe_wcn`, `load_wcn`) stands next to the WCN3990 one
(`probe_qca`, `load_qca`). On WCN786x `probe_peripheral` and
`load_peripheral` come before it. `transport` exposes a borrowed HCI port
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
   For WCN7850 and WCN786x, power the radio with `qcom-wcn-power` and open
   the port at 115200. `Config::line` says whether RTS and CTS are wired.
   A WCN786x first needs its peripheral core. Take `Config::wcn786x`, get
   the sole access from the power controller (`request`), call
   `probe_peripheral`, choose files by its version, call `load_peripheral`
   and `release` the access. Prepare its NVMs with `Nvm::prepare_wcn786x`,
   which can also set the device address.
   Call `probe_wcn` with the `Chip` of the board description, choose files
   by `Version::suffix` and prepare every NVM with `Nvm::prepare_wcn7850`
   or `Nvm::prepare_wcn786x` at one speed. `Files` takes the patch, a default NVM, NVMs by board ID
   and whether to read that ID or use a fixed one. Then call `load_wcn`.
   After a failure power-cycle, call `after_reset` and start over. Linux
   does so three times. Before power-off call `Port::shutdown` on the open
   port, then `after_reset`.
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

## WCN786x from the stock library

Nothing published describes this setup. The facts below come from static
reading of the stock library named above: command bytes, order, offsets,
file names, waiting times. **Nothing was run, neither that library nor this
driver on hardware.** No code was taken over. Function names are the
library's. `Peri` stands for `PeriPatchDLManager`, `Patch` for
`PatchDLManager`.

### The chip

`setVendorPropertiesDefault` turns `wcn786x` in the devicetree compatible
into SoC type Ganges (8) with the second type Brahma. The phone's node is
`qcom,wcn786x`. This holds unless a system property was set before, which
the files at hand do not show.

| Subject | Value | Evidence |
|---|---|---|
| SoC ID and ROM | 0x40210100 with 0x0100, 0x40210200 with 0x0200 | `HandleEdlCmdResEvt`, `ProcessPeriEdlPatchEvt`, `LoadPatchMaptable` |
| Product ID | 0x1e or 0x21. For Brahma the host takes 0x1e as 0x21 | the same |
| Peripheral core | `brhperifw10.tlv`, `brhperifw20.mbn` or `.tlv`, `brhperinv10.bin`, `brhperinv20.bin` | `Peri::LoadPatchMaptable` |
| Security core (TME-L) | `tmel_peach_10.elf`, `tmel_peach_20.elf` | `Peri::LoadTMELPatchMaptable` |
| Bluetooth | `brhbtfw10.tlv`, `brhbtfw20.mbn` or `.tlv`, `brhbtnv10.bin`, `brhbtnv20.bin` | `Patch::LoadPatchMaptable` |
| Ganges without Brahma | the same with `gng` for `brh` | the same |
| NVM by board | `.bin` becomes `.b` and the ID in two or four hex digits | `DownloadTlvFile` |
| Speed | 115200 at first, then code 0x0f, 4 Mbit/s | `HciUartTransport::Init`, `SetBaudRateReq` |

`cln` and `hmt` files belong to other chips. The stock host skips the speed
command only on a port that is already at 8 Mbit/s, which this type never
uses.

### The order

1. Power, then the sole access to the chip (`Peri::RequestPeriAccess`).
2. Wake byte 0xfd, up to ten times 10 ms apart. Setup goes on without an
   answer (`WakeUpSoC`).
3. `probe_peripheral`: version of core 0 (`PeriPatchVerReq`).
4. `load_peripheral`: speed, then arbitration (`PeriSocInit`, `Arbitrate`).
   State 0 means this host loads patch, board NVM, label and reset, 0x0b
   that UWB is loading, 0x17 that it is done. In the first two cases a
   notification ends the wait (`ConfigurePeriSoC`).
5. Wake byte, then the same for core 3 with one ELF file. States 5 and 6
   leave it out (`TmelSocInit`, `ConfigureTMESoC`).
6. Start of Bluetooth, confirmed by a notification (`ActivateSS`). End of
   the sole access.
7. `probe_wcn` and `load_wcn`: version, speed command again, patch, board
   ID, NVM, label, log off, HCI reset (`Patch::SocInit`).

So the assumption that Bluetooth needs no command before its patch was
wrong. The phone's devicetree has no UWB part. Bluetooth then always finds
the cores unpatched after power-on.

The peripheral requests use H:4 indicator 0x31 and the events 0x34, with
one byte of host ID after it. `wire::peri` has the formats
(`FramePeriHciPkt`, `GetVsHciEvent`, `ReadVsAsyncEvent`).

### Former assumptions

| Row | Verdict | Evidence |
|---|---|---|
| `REPLIES` | Confirmed: a completion of 0xfc00 echoes the request | `ReadVsHciEvent`, `HandleEdlCmdResEvt` |
| `versions` | Confirmed, see above. `Versions::Any` stays for later revisions | `HandleEdlCmdResEvt` |
| `SPEED` | Command and codes confirmed. Refuted: the answer counts. It comes at the new speed with status 1. The host waits 20 ms before it changes | `SetBaudRateReq`, `GetVsHciEvent` |
| `PATCH` | Confirmed for TLV type 1 and 243 bytes. New: ELF files go out unchanged with only the last segment acknowledged | `ReadTlvInfo`, `TlvDnldReq` |
| `NVM` | Speed in byte one of tag 17 confirmed. Refuted: the sleep bit is bit 0 of byte one in tag 27, and tag 17 keeps its own | `UpdateNewNvmFormat` |
| `BOARD` | Confirmed: count of two, then the ID, high byte first | `GetBoardIdReq` |
| `LOGGING` | Confirmed: 0xfc17 `14 00` | `EnableEnhControllerLog` |
| `LABEL` | Confirmed: counted text, read before the reset | `GetBuildInfoReq`, `SocInit` |
| `ADDRESS` | Refuted as the stock way, which writes NVM tag 2. The library can send 0xfc14, in display order, but no caller was found. **Still a flag** | `ReadTlvInfo`, `DataHandler::sendCommandWait` |
| `SLEEP` | Confirmed: 0xfd, 0xfc, 0xfe, on by default | `IbsHandler`, `WriteIbsCmd` |
| `SHUTDOWN` | Confirmed but incomplete, see below | `DataHandler::Close` |
| `FEATURES` | Open. The library asks 0xfc1d for a feature mask and only looks at a codec bit. **Still a flag** | `GetAddOnFeatureList` |
| starts at 115200 | Confirmed | `HciUartTransport::Init` |
| no command before the patch | Refuted | `PeriSocInit` |

`Carried` therefore has two flags left, `ADDRESS` and `FEATURES`. Neither
is needed for a working radio: `prepare_wcn786x` takes the address.

### Sleep and stop

The stock host repeats the wake byte every 10 ms and gives up after 276
(`StartWackTimer`), sleeps after 250 ms without traffic (`InitInt`,
`StartIdleTimer`) and waits up to a second for the radio's sleep byte
(`waitUntilSleepIndRecvd`). `Config::wcn786x` has these values, with 255
wake bytes.

`Port::shutdown` sends HCI reset, 0xfc08, the stop of Bluetooth, the
power-on speed, and goes to sleep. After that power may go. If UWB keeps it,
Bluetooth can start again through `probe_peripheral`, which finds the cores
loaded. The stock host waits two seconds for each answer
(`sendCommandWait`). By default it does not go that far: it keeps the power
and the firmware between uses and stops after 0xfc08.

### Not taken over

* The soft-SKU licence `cnss_softsku_peach.pfm`, sent after the NVM if the
  security core was loaded. The stock host goes on without it.
* The container of NVM and calibration data (`calibration.bin`) that the
  stock host sends if it has such data. Containers of type 4 are accepted,
  but not with a second section of type 2, which the calibration has.
* 0xfc0c for an external supply (`DisableInternalLdo`), which only a board
  setting asks for, and the wake-up by RXD at 38400 baud that an NVM can
  select (`CheckForWakeupMechanism`).
* Diagnostic reads: 0xfc1d features, OTP, coexistence version.

On two wires nothing holds back the answer to a speed command, so noise in
front of it is dropped. A WCN7850's answer is not waited for: whatever
arrives goes until the line has been silent for 5 ms. There is also no flow
control at 4 Mbit/s, so the host has to keep up: use the engine's DMA port.

To compare on the phone, the stock `msm_geni_serial` logs the first bytes of
every transfer in both directions (`dump_ipc`) on a rooted system. A logic
analyser on both wires shows the rest.

## Verification

| Area | Tier | Coverage |
|---|---|---|
| Whole crate | T0 | no_std, forbidden unsafe code, clippy, docs, bare metal and wasm32 |
| Framing, image and sleep invariants | T3 / T1 | Fourteen Kani harnesses, among them the opt-in rule for open points and the peripheral formats, and ten wire tests including four properties |
| Firmware | T2 | Nine tests covering speed, vendor status, exact segment multiples, address policy, setup cancellation and deadlines |
| WCN7850 and WCN786x setup | T2 | Thirteen tests: command order on four and two wires, acknowledgement by patch mode, NVM choice, address in the NVM, ELF patches, each open point withheld, unknown revisions, wrong files, failures, shutdown |
| WCN786x peripheral core | T2 | Eleven tests: every byte of the exchange, all fifteen arbitration states, each request refused and ignored, failed firmware start, wake bytes both ways, stages, three restarts beside UWB, removal at every access, two properties |
| Transport | T2 | Nine tests covering split packets, completions, removal, retransmission and ACL round trips through the host core |
| Power | T1 / T2 | Fifteen tests covering latch timing, failed output readback, status, retention order, 36 interrupted changes, timestamp IRQs, sleep and host-wake races including an event ordering property |
| Integration | T2 | Serial and GPIO stack, in-band wake over DMA, fence and sync audits, plus removal at 818 USI and pinctrl accesses, 521 GENI FIFO and TLMM accesses and 801 GENI DMA and TLMM accesses |
| OnePlus 15 stack | T2 | Two tests: `qcom-wcn-power`, `qcom-geni` DMA on two wires, peripheral core, setup, `bt-hci` with a connection, `btfm-swr` playback, shutdown and power-off in one run, and removal at each of 9093 UART accesses |
| Future placement | T1 | One Send test |

`hci_uart_wasm_demo` initializes a synthetic PatchRAM radio, brings
up the HCI stack, connects and disconnects, then sets up and stops a synthetic
WCN786x. Debug futures on x86-64 with `NopHal` measured 48 bytes for plain start, 648 and 800
for Broadcom probe and load, 488 and 856 for WCN3990 probe and load,
568 and 1528 for WCN7850 or WCN786x, 896 and 1552 for the latter's
peripheral core, 400 for the shutdown commands,
552, 168 and 488 for Qualcomm power-up, retention and shutdown, 296 for suspend, 152
for resume and 336 for close. The criterion benchmark compiles. No
timings recorded.

Miri covered both serial stacks and the in-band wake test. The quadratic removal
sweep ran natively.

## Known gaps

WCN786x firmware has never been loaded with this code. The peripheral
core's crash events are ignored, and a crash there is not told apart from a
silent radio. Controller memory dumps and the lost-phone beacon mode are
left out.

The host authenticates images, supplies resource policy, handles RF
coexistence and owns UART interrupt routing. No H:5, ISO scheduling,
firmware crash-dump collection, live controller tracing, USB Bluetooth
or alternate proprietary loaders. The transport recognizes Broadcom
diagnostic frames and discards them during normal HCI service. Direct
wire clients can inspect complete diagnostics with `Decoder`. The
model checks protocol, power and ordering with synthetic firmware.
No physical radio or external firmware has been exercised.
