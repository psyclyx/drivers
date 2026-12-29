# halos-hci-uart (`hci_uart`)

Bluetooth H:4 serial transport for `bt_hci`, including Broadcom PatchRAM,
Nitrous GPIO controls, Qualcomm firmware setup and in-band sleep. The
Qualcomm radios are WCN3990, WCN7850 and its successor WCN786x (Peach),
whose setup is an [assumption](#wcn786x-what-is-known-and-what-is-assumed).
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

`wire` owns formats, `ctrl` owns setup, `bcm` and `qca` own their
respective silicon operations. WCN7850 and WCN786x are revisions of the
same protocol, so they extend `qca` instead of getting a crate. Their path
(`Chip`, `probe_wcn`, `load_wcn`) stands next to the WCN3990 one
(`probe_qca`, `load_qca`). `transport` exposes a borrowed HCI port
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
   Call `probe_wcn` with the `Chip` of the board description, choose files
   by `Version::suffix` and prepare every NVM with `Nvm::prepare_wcn7850`
   at one speed. `Files` takes the patch, a default NVM, NVMs by board ID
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

## WCN786x: what is known and what is assumed

Known from the OnePlus SM8850 trees and mainline:

| Subject | WCN7850 | WCN786x | Source |
|---|---|---|---|
| Transport | UART | UART. `ttyHS0` belongs to Bluetooth and the SPI transports are neither loaded nor in the tree | `ueventd.qcom.rc`, `modules.load`, phone tree |
| Wires on this phone | board | TX and RX only, GPIO 30 and 31. No RTS, no CTS | phone tree, `qupv3_se20_2uart_pins` |
| Wake byte | 0xfd | 0xfd in `qcom,wakeup-byte` of the UART node | `hci_qca.c`, phone tree |
| Supplies and BT_EN order | `qca_soc_data_wcn7850` | `platform_vregs_info_peach`, shared with UWB | `hci_qca.c`, `btpower.c` |
| SoC ID | 0x40170100, 0101, 0200, listed as Hamilton (`hmt` files) | 0x40210100, 0x40210200 | vendor `btfm_slim_slave.h`, `btfm_swr_slave.h` |
| Audio | SLIMbus | SoundWire, `btfm-swr` | vendor `slimbus/`, `soundwire/` |

Nothing published describes the setup itself. It is in the vendor's
user-space library. The driver therefore repeats the WCN7850 steps and
makes the caller grant each one in `Chip::Wcn786x { carried, versions }`.
A step without its flag is left out, or refused before any byte is sent.
**Every row below is an assumption, not a fact.**

| `Carried` | Assumed for WCN786x | Test on the phone |
|---|---|---|
| `REPLIES` | EDL answers come in a command completion that echoes the request | `probe_wcn` with only this flag. A timeout means another format: look at the raw bytes |
| `versions` | The version reply carries 0x40210100 or 0x40210200. The vendor audio driver lists these. That the reply uses the same numbers is inferred from WCN3950, WCN3991 and WCN6855, where mainline checks it against such values | Same call. `Unsupported::Version` shows the actual ID. `Versions::Any` goes on regardless |
| `SPEED` | Command 0xfc48 with the same codes. The answer is not needed | `load_wcn` with `Image::Rom(3000000)`. The HCI reset after it only works if both sides changed |
| `PATCH` | TLV file of type 1 in 243-byte segments, last one acknowledged | Look at the first byte of the patch in the phone's Bluetooth firmware partition: 1 is TLV, 0x7f is ELF, which `Patch::parse` refuses. Then load it and check that the label changes |
| `NVM` | Speed in byte one of tag 17, sleep bits in tags 17 and 27 | Dump tags 17 and 27 of the phone's file. After the load the HCI reset must still be answered at the new speed |
| `BOARD` | Request 0x23 returns the ID in bytes four and five | Compare `Booted::board` with the suffixes of the NVM files. `Board::Fixed` goes without |
| `LOGGING` | 0xfc17 `14 00` stops the log | Set up with and without. Without, vendor events or ACL packets on handle 0x2edc should appear |
| `LABEL` | Request 0x20 returns a counted text | Read `Booted::label` |
| `ADDRESS` | 0xfc14 takes the address in display order | Pass an address. `load_wcn` reads it back and fails on a difference |
| `SLEEP` | In-band sleep as before. The wake byte supports it | Idle for two seconds and watch for 0xfe, then send a command and expect 0xfc for 0xfd |
| `SHUTDOWN` | 0xfc08 is answered before power-off | Call `Port::shutdown` and look for the completion. Power off as usual if it times out |
| `FEATURES` | Simultaneous discovery and wideband speech | Scan LE during an inquiry, and make a wideband call |

Two more assumptions have no flag because the steps cannot do without
them: the radio starts at 115200 baud, and it needs no extra command before
the patch (WCN6750 does). The first test above settles the former.

On two wires nothing holds back an answer to the speed command. The
driver drops whatever arrives until the line has been silent for 5 ms.
There is also no flow control at 3 Mbit/s, so the host has to keep up:
use the engine's DMA port.

The shortest way to the facts is the vendor stack itself. The stock
`msm_geni_serial` logs the first bytes of every transfer in both
directions (`dump_ipc`), enough to read each command, its answer and their
order on a rooted stock system. A logic analyser on both wires shows
the rest.

## Verification

| Area | Tier | Coverage |
|---|---|---|
| Whole crate | T0 | no_std, forbidden unsafe code, clippy, docs, bare metal and wasm32 |
| Framing, image and sleep invariants | T3 / T1 | Eleven Kani harnesses, among them the opt-in rule for carried steps, and ten wire tests including four properties |
| Firmware | T2 | Nine tests covering speed, vendor status, exact segment multiples, address policy, setup cancellation and deadlines |
| WCN7850 and WCN786x setup | T2 | Eleven tests: mainline command order on four and two wires, acknowledgement by patch mode, NVM choice, each carried step withheld, unknown revisions, wrong files, failures, shutdown |
| Transport | T2 | Nine tests covering split packets, completions, removal, retransmission and ACL round trips through the host core |
| Power | T1 / T2 | Fifteen tests covering latch timing, failed output readback, status, retention order, 36 interrupted changes, timestamp IRQs, sleep and host-wake races including an event ordering property |
| Integration | T2 | Serial and GPIO stack, in-band wake over DMA, fence and sync audits, plus removal at 818 USI and pinctrl accesses, 521 GENI FIFO and TLMM accesses and 801 GENI DMA and TLMM accesses |
| OnePlus 15 stack | T2 | Two tests: `qcom-wcn-power`, `qcom-geni` DMA on two wires, setup, `bt-hci` with a connection, `btfm-swr` playback, shutdown and power-off in one run, and removal at each of 7879 UART accesses |
| Future placement | T1 | One Send test |

`hci_uart_wasm_demo` initializes a synthetic PatchRAM radio, brings
up the HCI stack, connects and disconnects, then sets up a synthetic
WCN786x. Debug futures on x86-64 with `NopHal` measured 48 bytes for plain start, 648 and 800
for Broadcom probe and load, 488 and 856 for WCN3990 probe and load,
568 and 1152 for WCN7850 or WCN786x, 240 for the shutdown command,
552, 168 and 488 for Qualcomm power-up, retention and shutdown, 296 for suspend, 152
for resume and 336 for close. The criterion benchmark compiles. No
timings recorded.

Miri covered both serial stacks and the in-band wake test. The quadratic removal
sweep ran natively.

## Known gaps

WCN786x firmware has never been loaded with this code, see the table
above. Not known: its file names and container, its speed on the stock
system, and whether a Bluetooth restart next to a running UWB needs a
command in place of the missing BT_EN edge. ELF patches, controller
memory dumps and the lost-phone beacon mode are left out.

The host authenticates images, supplies resource policy, handles RF
coexistence and owns UART interrupt routing. No H:5, ISO scheduling,
firmware crash-dump collection, live controller tracing, USB Bluetooth
or alternate proprietary loaders. The transport recognizes Broadcom
diagnostic frames and discards them during normal HCI service. Direct
wire clients can inspect complete diagnostics with `Decoder`. The
model checks protocol, power and ordering with synthetic firmware.
No physical radio or external firmware has been exercised.
