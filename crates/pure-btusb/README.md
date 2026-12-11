# pure-btusb

A pure, verified, `no_std` reimplementation of Linux's Bluetooth USB
transport (`drivers/bluetooth/btusb.c`, now `btusb_main.c`): which
devices it binds and with which quirks, where HCI commands, events and
ACL data travel over USB, how events and ACL packets are reassembled from
interrupt and bulk transfers, and the setup hooks that need no firmware.
It sits on `pure-usb`'s `HostController` and implements `pure-bt-hci`'s
`Transport`. No allocation, no `unsafe`, no locks, no atomics.

## Scope

| Area | Implemented |
|------|-------------|
| Tables (`quirks.rs`) | `BTUSB_*` (all 30 flags, Linux's bits) as a `pure_hw::flags!` set; `btusb_table[]` (32 rows) and `quirks_table[]` (376 rows) transcribed mechanically from the source in Linux's order with their comments; `usb_match_one_id` for the five row kinds incl. "an interface-class row without a vendor does not match a vendor-specific device"; `btusb_probe`'s table half (`IFNUM_2`, the `quirks_table` lookup when the binding row has no flags, `IGNORE`), the `ATH3012` ROM rule (`btusb_qca_need_patch`), and its flag half: `HCI_QUIRK_*` per flag (CW6622, BCM2045, MediaTek, SWAVE, Intel boot, ATH3012, QCA ROME/WCN6855, Actions Semi, WRONG_SCO_MTU, WIDEBAND_SPEECH, INVALID_LE_STATES, Digianswer, CSR with its `bcdDevice < 0x117` and fake-id rules, sniffer), the command request (`USB_TYPE_CLASS`/0x00, AMP's interface recipient and 0x2b, Digianswer's vendor type), the setup hook, whether the SCO interface is claimed, `BTUSB_USE_ALT3_FOR_WBS`; the `reset`/`force_scofix`/`disable_scofix` module parameters. |
| Probe (`probe.rs`, `lib.rs`) | The interface to bind (altsetting 0, first match), `usb_find_common_endpoints` (interrupt IN, bulk IN/OUT), the SCO interface `ifnum + 1` and its altsettings, Bulk Serialization Mode detection (altsetting 1 with only a bulk pair), the `QCA_GET_TARGET_VERSION` vendor request for an `ATH3012` with `bcdDevice <= 0x0001`; `btusb_work`'s SCO altsetting choice (CVSD 2/4/5 for 16-bit voice or the link count, transparent 6, 3 when the MTU allows and the device prefers it, else 1) and its selection through `pure_usb::enumerate::set_interface`. |
| Reassembly (`reasm.rs`) | `Reassembler<N>`: `btusb_recv_intr`, `btusb_recv_bulk`, `btusb_recv_isoc` as one state machine: header first, then the announced length, `-EILSEQ` when it exceeds the frame buffer, `btusb_recv_intr`'s "Unexpected continuation" drop of a sub-header tail; stops at each packet so a transfer holding several is handed out one at a time; reads from any `ByteSource` (the transfer's DMA buffer), one copy. |
| Transport (`transport.rs`) | `BtUsb<HC, D>`: `btusb_open` (one interrupt transfer of `HCI_MAX_EVENT_SIZE`, or the endpoint's max packet for the fake CSR 0a12:0001, and two bulk transfers of `HCI_MAX_FRAME_SIZE` in flight), `btusb_close`/`btusb_flush` (cancel, drop partial packets), commands as control OUT transfers with the binding's request (`alloc_ctrl_urb`), ACL and ISO out on bulk OUT from the caller's segment (`alloc_bulk_urb`), receive: completions in order (bulk transfers reassembled in completion order), resubmission when a transfer's bytes are used up, failed transfers counted and resubmitted (`btusb_*_complete`), device gone → `XportError::Gone`. |
| Setup (`setup.rs`) | `btusb_setup_csr`: Read Local Version, Linux's clone test (manufacturer 10 and HCI revision = LMP subversion, the build-number bounds per Bluetooth version, the 0x0134 clone), the six clone quirks set and `RESET_ON_CLOSE`/`SIMULTANEOUS_DISCOVERY` cleared; `btusb_setup_bcm92035` (vendor command 0xfc3b, failure only logged). Firmware setups are reported as `FirmwareSkipped`. |

Linux files covered: `drivers/bluetooth/btusb_main.c`: the flag
`#define`s, `btusb_table[]`, `quirks_table[]`, `btusb_probe` (everything
but the GPIO/OOB-wake/diag/autosuspend plumbing and the vendor
callbacks it installs), `btusb_open`, `btusb_close`, `btusb_flush`,
`btusb_send_frame` (command, ACL, ISO), `alloc_ctrl_urb`,
`alloc_bulk_urb`, `btusb_submit_intr_urb`, `btusb_submit_bulk_urb`,
`btusb_intr_complete`, `btusb_bulk_complete`, `btusb_recv_intr`,
`btusb_recv_bulk`, `btusb_recv_isoc` (as the reassembler), `btusb_work`'s
altsetting choice, `__set_isoc_interface`, `btusb_find_altsetting`,
`btusb_setup_csr`, `btusb_setup_bcm92035`, `btusb_qca_need_patch`;
`include/linux/usb.h`'s `usb_match_one_id` rules.

Deliberate deviations:

* Bulk Serialization (H:4) mode is detected and logged but not selected:
  the legacy protocol is used, which is Linux's own fallback when
  selecting altsetting 1 fails.
* `btusb_reset` (`usb_queue_reset_device`) is the caller's: the USB core's
  `port_init` with `existing` resets and verifies the device.
* A command's control transfer is awaited (bounded by `HCI_CMD_TIMEOUT`)
  before the HCI core waits for its answer; Linux submits the URB and
  returns.

## Layout and ownership

```
src/lib.rs        crate docs + probe() + BtUsb::select_isoc_alt
src/quirks.rs     BtUsbFlags, Match, Id, BTUSB_TABLE, QUIRKS_TABLE, match_interface, binding, Params, Setup
src/probe.rs      find_interface, layout, Layout, Ep, isoc_alt, AirMode
src/reasm.rs      Reassembler, Fed
src/transport.rs  BtUsb (pure_bt_hci::Transport), RX_BUFFER, CMD_BUFFER, Stats
src/setup.rs      csr_is_fake, csr_quirks, run, SetupOutcome
src/ctrl.rs       Config, Timeouts
src/error.rs      Error, Wait, Invalid, Unsupported
src/proofs.rs     Kani harnesses
tests/            usb.rs: dongle on pure-usb-model through pure-usb, pure-btusb and pure-bt-hci
benches/          reassembly and table lookup against HostDma
```

`BtUsb<HC, D>` owns the host controller handle (an owned host, or the
caller's shared handle implementing `HostController`), the enumerated
device, its `Layout` and `Binding`, a receive DMA buffer of
`RX_BUFFER` (2316) bytes and a command DMA buffer of `CMD_BUFFER` (258)
bytes, and the two reassemblers (260 and 1028 bytes). It is the transport
a `pure_bt_hci::Controller` owns while the controller is up
(`into_transport` gives it back; `into_parts` gives back host and
buffers). Outbound ACL payload stays in the caller's memory.

Dependencies: `pure-hw`, `pure-usb` (the USB core this class driver binds
through) and `pure-bt-hci` (the HCI core whose transport it is), the same
layering as `pure-virtio` → `pure-scsi`.

A USB class driver has no PCI identity, so there is no `Config::for_pci`:
`probe` keys the tables on the USB ids, and `Config::LINUX` holds the
bounds (`HCI_CMD_TIMEOUT` for a command's control transfer,
`USB_CTRL_GET_TIMEOUT` for the vendor request) and the module parameters.

## Verification

| Component | Tier | How |
|-----------|------|-----|
| `quirks` | T0 T1 T3 | table sizes and spot rows against `btusb_main.c`; unit tests of the generic, CSR (both `bcdDevice` sides), ignored, vendor-specific-class, `IFNUM_2`, Intel-bootloader and module-parameter cases; proptest: first match wins over every `quirks_table` row, `binding` total for all flags; Kani: `match_rules`, `binding_shape`, `ath3012_rule` |
| `reasm` | T0 T1 T3 | unit tests (split events, two events and a stray byte in one transfer, oversized ACL, empty ACL, feeding while a packet waits); proptest: any split of a stream of ACL packets reassembles to the same packets, an event cut anywhere comes out whole, garbage never overflows; Kani: `event_any_split`, `acl_never_overflows` |
| `probe` | T0 T1 T2 T3 | unit tests of the altsetting policy; proptest of its range; Kani: `isoc_alt_policy`; scenarios read the layout off the model's descriptors |
| `setup` | T0 T1 T2 T3 | Linux's legit CSR builds and known clones; proptest of the rules; Kani: `csr_rule`; scenario: clone detected over USB (quirks changed, Reset at init) and a real CSR keeps `RESET_ON_CLOSE` |
| `transport` | T0 T2 | 12 scenarios with `pure-btusb-model` on `pure-usb-model`'s bus, enumerated and configured by `pure-usb`: generic dongle bring-up (40 commands as class requests, the same sequence as the direct transport), events split into 1/2/5/16-byte interrupt transfers, ACL echo with whole, coalesced and 3/7-byte bulk transfers and credits back, LE scan with coalesced events, Digianswer vendor requests, CSR clone, Silicon Wave quirks, declined device, Bulk Serialization altsetting detected, SCO altsetting selection and SCO send refused, unplug → `ControllerGone`, hardware error through the interrupt endpoint then recover (transfers cancelled and resubmitted) |

Counts: 16 unit tests, 12 integration tests; all pass under `cargo
nextest run -p pure-btusb -p pure-btusb-model`.

T0: `#![forbid(unsafe_code)]`, clippy pedantic clean, builds for
`wasm32-unknown-unknown` and `x86_64-unknown-none`. The USB core, this
crate, the HCI core and both models build for `wasm32-wasip1` and run
under wasmtime (`crates/pure-btusb-model/examples/btusb_wasm_demo.rs`:
enumerate, probe, bring up, print BD_ADDR and version).

Kani (`scripts/kani.sh -p pure-btusb`): 7 harnesses in `src/proofs.rs`,
all verified; the longest (`acl_never_overflows`, two 5-byte transfers into
a 6-byte frame buffer) takes about 55 s, `event_any_split` about 32 s.
Longer streams and every split point are the proptests' job.

## Performance

`cargo bench -p pure-btusb --bench datapath`, release profile, x86_64,
from `HostDma` memory:

| Bench | Time | What |
|-------|------|------|
| `reasm_event` | 8.8 ns | a 12-byte Command Complete fed, completed, released |
| `reasm_acl_1021` | 20.5 ns | a 1025-byte ACL packet in one bulk transfer (one copy) |
| `reasm_acl_1021_in_64b_transfers` | 112 ns | the same packet as seventeen 64-byte full-speed transfers |
| `match_interface_generic` | 670 ns | probe-time lookup of an unlisted generic dongle (all 408 rows) |

The USB transfers themselves cost what the host controller's driver
costs (`pure-xhci`'s README); the HCI accounting what `pure-bt-hci`'s
does. Numbers from one run on the development machine.

## Integrating

```text
after pure-usb enumerated and configured the device:
  (layout, binding) = pure_btusb::probe(&mut host, hal, &Config::LINUX, &dev, &config, &mut scratch).await?
  xport = BtUsb::new(host, dev, layout, binding, rx_dma, cmd_dma, Config::LINUX)?
  hci   = pure_bt_hci::Controller::new(xport, pure_bt_hci::Config::with_quirks(binding.quirks))
  hci.open(hal).await?
  pure_btusb::setup::run(&mut hci, hal, binding.setup, dev.descriptor.device_version).await?
  hci.init(hal).await?
```

## Known gaps

* SCO data: isochronous transfers (`alloc_isoc_urb`, `btusb_recv_isoc`
  wiring, the mSBC packet layout of altsetting 6) are not moved; the
  altsetting is selected and `send_data` for SCO says `NoEndpoint`. The
  reassembler handles SCO framing.
* Bulk Serialization (H:4) mode (see deviations).
* Vendor firmware: Intel (`btintel`), Broadcom patchram/Apple (`btbcm`),
  Realtek (`btrtl`), MediaTek (`btmtk`), Qualcomm/Atheros (`btqca`,
  `btusb_qcom`), Marvell; their vendor event filters (`recv_event`
  overrides) and `set_bdaddr` hooks. Such controllers come up with their
  ROM firmware, which may not be enough.
* The Broadcom diagnostic interface, autosuspend and remote wakeup,
  out-of-band wake, `force_poll_sync`, the DMI reset-resume table,
  `btusb_reset` (caller's USB reset), suspend/resume and the deferred TX
  anchor.
* QEMU: no scenario. QEMU removed `-device usb-bt-dongle` with its
  Bluetooth emulation in 5.0; the installed QEMU (11.1) has none, so the
  crate is tested against `pure-btusb-model` on `pure-usb-model`'s bus
  only. The same transport would run over `pure-usb`'s `XhciHost`
  unchanged.
