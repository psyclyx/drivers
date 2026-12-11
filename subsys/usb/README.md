# pure-usb

A pure, verified, `no_std` reimplementation of the Linux USB core
(`drivers/usb/core`) and of the class drivers a machine needs to boot from
and type on a USB device, over [`pure-hw`](../../base/hw). No allocation, no
`unsafe`, no locks, no atomics. The core sits on a `HostController` trait
(Linux's `struct hc_driver` plus URBs); with the `xhci` feature,
`xhci::XhciHost` implements it over [`pure-xhci`](../../drivers/usb/xhci).

## Scope

| Area | Implemented |
|------|-------------|
| Wire (`wire/`) | SETUP packet and every standard request; device, configuration, interface, IAD, endpoint, SuperSpeed companion descriptors; BOS (USB 2.0 extension, SuperSpeed, SSP, Container ID, PTM); strings with `usb_string_sub` fix-ups and UTF-16 → UTF-8; the hub class (USB 2 and SS hub descriptors, port/hub status and change words, every feature selector and class request); the HID descriptor with `usbhid_parse`'s count fix-up, boot keyboard/mouse reports, HID class requests, Linux's `usb_kbd_keycode[]`; the Bulk-Only CBW/CSW. |
| Configuration parsing (`config.rs`) | `usb_parse_configuration`/`_interface`/`_endpoint`/`_ss_endpoint_companion` as an allocation-free iterator of items and `Notice`s (each of Linux's `dev_notice`/`dev_warn` fix-ups is a variant): pre-scan with interface counting and IADs, duplicate altsettings and endpoints, reserved address bits, endpoint 0, `bInterval` and max-packet clamping per speed and type, eUSB2, the endpoint-ignore quirk, synthesised companions; `Configuration<I, E>` collects it at fixed capacity. |
| Quirks (`quirks.rs`) | `usb_quirk_list[]` (all 146 rows, Linux order), the interface list, the AMD resume list, `usb_endpoint_ignore[]`, `hub_id_table[]` hub quirks, `usb_detect_quirks` with the dynamic list XOR, persist policy. `Quirks` bits equal `USB_QUIRK_*`. |
| Hub driver (`hub.rs`) | Root and external hubs through one `Hub`: port status, SET/CLEAR_FEATURE, power on with the power-good delay, debounce, hot and warm reset with Linux's waits and retries, disable, TT clear, `hub_configure` (descriptor, port count checks, TT and multi-TT, power budget, hub delay, `update_hub_device`), `hub_activate(HUB_INIT)`, and the decisions of `port_event`/`hub_event` (change bits, EMI re-enable, over-current cool-down, SS.Inactive warm reset) and `hub_irq`. |
| Enumeration (`enumerate.rs`) | `hub_port_connect` (debounce, `PORT_INIT_TRIES` with the power cycle halfway, bus-powered hub check) and `hub_port_init` (both schemes with `use_both_schemes`, `get_bMaxPacketSize0`, ep0 fix-up, speed-change checks, SET_ISOCH_DELAY, BOS, LPM parameters and SET_SEL), descriptor reads with Linux's retries, `usb_choose_configuration`, `usb_new_device` → `configure`, SET_CONFIGURATION, SET_INTERFACE (with `NO_SET_INTF`), CLEAR_HALT, strings with the language table, disconnect. |
| LPM (`lpm.rs`) | `usb_device_supports_lpm`, the MEL/PEL/SEL arithmetic of `usb_set_lpm_parameters`, the SET_SEL payload, USB 2 hardware LPM policy. |
| HID boot (`class/hid.rs`) | `usb_kbd_probe`/`usb_mouse_probe` matching, start (SET_PROTOCOL boot, SET_IDLE 0), the report transfer, `usb_kbd_irq`'s key diff and status handling, LEDs via SET_REPORT, mouse reports. |
| Mass storage (`class/storage.rs`) | `usb_stor_Bulk_transport` (CBW, data stage, CSW with the zero-length and stall retries, tag/status/learnt-signature checks, the INQUIRY/READ CAPACITY residue heuristic, babble), `interpret_urb_result` (stall → CLEAR_HALT), `usb_stor_Bulk_max_lun`, `usb_stor_Bulk_reset` run automatically on a transport error; the transport-relevant `US_FL_*` flags. SCSI commands are built and decoded with [`pure-scsi`](../../spec/scsi) (`scsi`, a direct dependency): `BulkOnly::execute` takes a `scsi::Command` and derives the data stage's direction and length from it; the residue heuristic keys on `scsi::opcode`. |
| xHCI glue (`xhci.rs`, feature `xhci`) | `XhciHost` over a running `pure-xhci` controller: `xhci_get_port_status`/`xhci_hub_control` for the root hub; `xhci_alloc_dev`, `xhci_setup_device` (BSR and real address), `xhci_check_ep0_maxpacket`, `xhci_check_bandwidth`, `xhci_update_hub_device`, `xhci_discover_or_reset_device`, `xhci_free_dev`, `xhci_endpoint_reset`; events routed into a fixed completion queue. Streams (`xhci_alloc_streams`/`xhci_free_streams`: Stream Context Arrays and per-stream rings carved from the slot's spare rings, Configure Endpoint with MaxPStreams/LSA, stream doorbells, events routed to the stream ring the TRB lives on, per-stream Set TR Dequeue on halt and cancel) and isochronous TDs (`xhci_queue_isoc_tx` per packet: TBC/TLBPC, SIA or a Frame ID with CFC, errors never halt, missed-service skips reported per packet; MFINDEX as the frame number). |
| Host extensions (`host.rs`) | Additive `HostController` methods with `Unsupported` defaults: `alloc_streams`/`free_streams`/`submit_stream` (`usb_alloc_streams`, `urb->stream_id`) and `submit_isoch` (one `iso_frame_desc` per call, `IsochStart::Asap` or a frame) + `frame_number`. Implemented by `XhciHost` and by `pure-usb-model`'s host. The class drivers that use them are separate crates: [`pure-usb-uas`](../../drivers/storage/usb-uas), [`pure-usb-audio`](../../drivers/sound/usb-audio); [`pure-usb-ncm`](../../drivers/net/usb-ncm) uses bulk and interrupt only. |

Linux files covered: `drivers/usb/core/{hub.c,hub.h,message.c,config.c,quirks.c,generic.c}`,
`include/uapi/linux/usb/{ch9.h,ch11.h}`, `include/linux/usb/quirks.h`,
`include/linux/hid.h` (descriptor), `drivers/hid/usbhid/{usbkbd.c,usbmouse.c}`
and the boot-interface parts of `hid-core.c`,
`drivers/usb/storage/transport.c` (Bulk-Only), `include/linux/usb/storage.h`,
`include/linux/usb_usual.h` (flags), and with `xhci`, the device/endpoint
paths of `drivers/usb/host/xhci.c` and `xhci-hub.c`. Every nontrivial
sequence cites its Linux function.

Deliberate deviations, each documented where it happens:
`ep0_max_packet` treats `bMaxPacketSize0 == 16` at SuperSpeed as invalid
(Linux stores 65536 in a 16-bit field, i.e. 0); the HID boot driver sends
SET_PROTOCOL(boot) (Linux's `usbkbd` relies on the device's report layout
matching boot); key events report modifier *changes* only and a usage
repeated in one report once (what Linux's input core delivers);
`BosSet` clamps `wTotalLength` to the bytes given.

## Layout and ownership

```
src/lib.rs        crate docs: layers, ownership, concurrency, waiting, Lifecycle, kernel wiring
src/wire/         ch9.rs bos.rs string.rs hub.rs hid.rs bot.rs   (pure codecs)
src/config.rs     ConfigParser (iterator), Configuration<I, E>, Notice
src/quirks.rs     Quirks / HubQuirks (hw::flags!) and the Linux tables
src/lpm.rs        LPM decisions
src/host.rs       HostController trait, Topology, Transfer, Completion, transfer_msg
src/hub.rs        Hub (root and external), PortEvent, HubEvent
src/enumerate.rs  Device, port_connect/port_init, configure, set_configuration, ...
src/class/        hid.rs (BootInterface, Keyboard), storage.rs (BulkOnly)
src/xhci.rs       XhciHost (feature "xhci")
src/ctrl.rs       Config { timeouts: Timeouts::LINUX, retries, policy }
src/proofs.rs     Kani harnesses
tests/            enumerate, hid, storage, properties (pure-usb-model); xhci (pure-xhci-model)
benches/          criterion data path against hw::NopHal + HostDma
```

The caller owns every value: the host controller, one `Hub` per hub, one
`Device` per device (plain `Copy` data), a scratch `DmaBuffer` for control
data stages, and per class binding a `BulkOnly` with its 32-byte `iobuf`
or a `Keyboard` with its report buffer. Control-path functions are
`async` and take what they touch by reference; data paths
(`BootInterface::submit`, `Keyboard::report`, `HostController::poll` /
`take_completion`) are synchronous. The hub event loop is the caller's
(Linux's `hub_event` workqueue); `lib.rs` shows it, and
`tests/common/mod.rs` and the wasm demo implement it in 60 lines.

`pure-usb` has no PCI identity, so there is no `Config::for_pci`; the
host controller below it has one. `Config::LINUX` is used as is; tests
shorten only the 6 s storage reset settle.

The default build depends on `pure-hw` and `pure-scsi` (pure codecs with no
dependency beyond `pure-hw`, shared with `pure-virtio` and `pure-ufs`), for
the mass-storage class's SCSI commands. The `xhci` feature adds a
dependency on `pure-xhci` (another driver crate) for the glue; it is off
by default.

## Verification

| Component | Tier | How |
|-----------|------|-----|
| `wire::ch9`, `bos`, `string`, `hub`, `hid`, `bot` | T0 T1 T3 | proptest round trips and totality for every descriptor and report; Kani: `setup_packet_roundtrip`, `ep0_max_packet_total`, `endpoint_descriptor_roundtrip`, `device_descriptor_prefix`, `hub_descriptor_total`, `hid_descriptor_fixup`, `string_descriptor_length`, `cbw_roundtrip`, `cbw_new_keeps_cdb`, `csw_roundtrip`, `keyboard_diff_transitions`, `mouse_report_total` |
| `config` | T0 T1 T2 T3 | unit tests for each Linux fix-up; proptest: random blobs never panic and every kept interval/max-packet is legal; Kani: `interval_fixup_in_range`, `fls_matches_definition`, `maxpacket_limits_sane`; every scenario parses real blobs |
| `quirks` | T0 T1 | table count and order against `quirks.c` (146 rows, its 4 out-of-order rows kept), spot checks, bit numbers |
| `lpm` | T0 T1 T3 | arithmetic against hand-computed `hub.c` values; proptest monotonicity; Kani: `set_sel_payload_bounds` |
| `host::Topology`, `ctrl::EnumPolicy` | T0 T1 T3 | Kani: `route_string_nibbles`, `scheme_choice` |
| `hub`, `enumerate` | T0 T2 | 13 scenarios against `pure-usb-model`: every speed on root ports, ep0 fix-up, SuperSpeed BOS/old scheme, devices behind an external hub (route strings, TT, hub port power), stalled descriptor retry, enable/address failures, retries exhausted, vanished host, disconnect/reconnect, over-current, strings; plus 4 against `pure-xhci-model` through `XhciHost` |
| `class::hid` | T0 T1 T2 T3 | 4 scenarios (start requests, LEDs, report → key events, transaction error → resubmit, cancel, disconnect, boot mouse); proptest over random report sequences through the model: events replay to the last report |
| `class::storage` | T0 T1 T2 | 11 scenarios (max LUN incl. stall and `SINGLE_LUN`, INQUIRY, READ CAPACITY, READ/WRITE(10), CHECK CONDITION + REQUEST SENSE, CSW stall, zero-length CSW, data-stage stall, wrong tag and phase error → reset recovery, bogus residue → `IGNORE_RESIDUE`, unplug, short iobuf); unit tests of the CSW rules; proptest: random block I/O matches a shadow disk |
| `xhci` | T0 T2 | 2 unit tests (PORTSC → ch11, completion codes), 6 scenarios against `pure-xhci-model` (full/high/super enumeration and configuration, bulk loopback 0..70000 bytes, stall + CLEAR_HALT, NAK timeout + cancel, disconnect and slot reuse; streams: 4 streams per endpoint from 10 spare rings, per-stream loopback served out of order, cancel across streams, free and plain bulk again, double allocation refused; isochronous: OUT packets ASAP and by frame, IN packets of 1024/1000/0/0 bytes with no halt, plain submit refused), and the QEMU scenarios below |

Counts: 44 unit tests (42 + 2 with `xhci`), 36 integration tests (13
enumerate, 4 hid, 11 storage, 2 properties, 6 xhci); all pass under
`cargo nextest run -p pure-usb -p pure-usb-model --features pure-usb/xhci`.

T0: `#![forbid(unsafe_code)]`, clippy pedantic clean with and without
`xhci`, builds for `wasm32-unknown-unknown` and `x86_64-unknown-none` (both
with and without `xhci`). The core, the model and the simulator also build
for `wasm32-wasip1` and run under wasmtime
(`subsys/usb/model/examples/usb_wasm_demo.rs`: a hub with a keyboard
and a disk behind it, INQUIRY, READ(10), one key).

Miri: `PROPTEST_CASES=8 MIRIFLAGS=-Zmiri-disable-isolation miri test -p
pure-usb --lib` is clean (42 tests).

Kani (`scripts/kani.sh -p pure-usb`): 18 harnesses in `src/proofs.rs`, all
verified (the longest about 48 s); they are listed in the table above.
`keyboard_diff_transitions` assumes the boot layout (no 0xE0..=0xE7 usages in the key array).

The model (`pure-usb-model`) is an HCD-level model: it implements
`HostController` itself (root ports with power, reset timing, enable,
over-current and change bits; slots bound to route strings through
external hubs; host-side endpoint halt after a stall; NAKing interrupt
endpoints) inside a `sim::Sim`, so the virtual clock drives resets
and every data stage moves through bus memory. Its devices (hub, boot
keyboard/mouse, Bulk-Only disk with a RAM disk and the SCSI commands a
host uses at bring-up) build every descriptor and reply from the
specifications; only SETUPs and CBWs are decoded with this crate's `wire`
module. Faults: `ModelHost::inject(Fault)`, per-device `DeviceFaults`,
`ModelHost::vanish()`.

QEMU (`scripts/qemu-run.sh`, scenario `usb_storage_and_keyboard` in
`harness/boot-qemu/src/scenarios/usb.rs`, feature `usb`): on bare-metal
aarch64 against `qemu-xhci`, using only `pure-xhci` + `pure-usb`, the root
hub is activated, a SuperSpeed `usb-storage` (port 1) and a high-speed
`usb-kbd` (port 6) are enumerated and configured, the disk answers
GET_MAX_LUN, INQUIRY ('QEMU' 'QEMU HARDDISK' '2.5+'), READ CAPACITY
(32768 × 512) and a WRITE(10)/READ(10) round trip on LBA 1, and the
keyboard gets SET_PROTOCOL, SET_IDLE, LEDs on and off, and one pending
report transfer that is then cancelled. PASS in about 0.5 s.

Streams and isochronous transfers over `XhciHost` run against QEMU in
`harness/boot-qemu/src/scenarios/usb_classes.rs` (feature `usb-classes`):
`usb_uas_streams` on a second `qemu-xhci` with `usb-uas` + `scsi-hd`
(`pure-usb-uas` allocates 4 streams on each of the status, data-in and
data-out pipes from 16 spare rings; INQUIRY, READ CAPACITY, WRITE(10), then
two READ(10)s in flight on streams 1 and 2; streams freed at unbind; about
0.3 s), and `usb_audio_playback` with `usb-audio` on the first controller
(`pure-usb-audio` opens 48 kHz stereo S16 and plays 60 one-packet
isochronous TDs in 60 ms with no errors; about 0.8 s). The UAS controller
has one slot of 20 rings because an `XhciHost` is held by value (about
38 KiB at that size) on a 256 KiB bare-metal stack.

## Performance

`cargo bench -p pure-usb --bench datapath`, release profile (LTO fat,
codegen-units 1), against `hw::NopHal` with `HostDma` memory, per
operation:

| Bench | Time | What |
|-------|------|------|
| `kbd_report` | 22 ns | boot keyboard report from DMA memory to key events (`sync_for_cpu`, decode, `usb_kbd_irq` diff) |
| `bot_cbw` | 20 ns | a `scsi::Command` READ(10) (opaque to the optimiser) wrapped in a CBW, written into the iobuf and handed to the device (12.8 ns before the switch to `pure-scsi`, when the bench passed a raw 10-byte CDB slice; the difference is the opaque 24-byte `Command` and its runtime CDB length) |
| `bot_csw` | 5.6 ns | CSW read back and judged (tag, signature, residue rules) |
| `hub_status` | 1.4 ns | GET_STATUS(port) reply decode |
| `config_parse_storage` | 173 ns | control path: a 32-byte mass-storage configuration |
| `config_parse_composite` | 287 ns | control path: keyboard + mouse + storage with an altsetting |

The per-transfer cost of the host underneath is `pure-xhci`'s (see its
README). Numbers from one run on the development machine; they move a
few percent run to run.

## Integrating

```text
host  = XhciHost::new(ctrl, cmd_ring, intr0, dcbaa, slot_memory, TRBS_PER_SEGMENT)   // or your HCD
root  = Hub::root(&host)
bits  = root.activate(&mut host, hal, &cfg, &mut scratch).await?
for each port in bits / host.take_port_changes():
    ev = root.port_event(&mut host, hal, &cfg, &mut scratch, port, pending).await?
    if ev.connect_change:
        Connect::Device(mut dev) = enumerate::port_connect(&mut root, &mut host, hal, &cfg, &mut scratch, port, ev.status, ev.change).await?
        config = enumerate::configure::<_, _, _, 8, 16>(&mut host, hal, &cfg, &mut dev, &mut scratch).await?
        hub:      Hub::configure(..).await?.activate(..).await?  and service its ports the same way
        keyboard: k = BootInterface::probe(&config, 0)?; k.start(..).await?; k.submit(..)?
                  on completion: keyboard.report(&bytes) -> KeyEvents; resubmit_after(&status)
        disk:     s = BulkOnly::probe(&config)?; s.get_max_lun(..).await?
                  s.command(.., lun, &cdb, Data::In(seg)).await? -> CommandStatus
```

## Known gaps

* Suspend/resume, remote wakeup, autosuspend; USB-PERSIST beyond the
  policy decision; `usb_reset_device` as one call (the pieces are
  `port_init` with `existing` and `device_descriptor_changed`).
* CB/CBI storage transports, `unusual_devs.h`
  (flags are the caller's), SCSI auto-sense, and the "device skipped the
  data phase" CSW check (it needs to read the data buffer).
* The full HID report-descriptor parser: only boot-protocol devices are
  driven.
* xHCI glue: one polled interrupter; transfer rings use
  `NO_SOFT_RETRY` (a transaction error halts and is reported rather than
  soft-retried); `reset_endpoint` on an endpoint that is not halted does
  not reset the data toggle; command waits use `pure-xhci`'s command
  timeout rather than the core's bound; no external hub has been run over
  xHCI (only over the model); a full 64-entry completion queue drops and
  counts (`dropped_completions`). Streams use primary Stream Context Arrays
  only (no secondary arrays), sized from the device's spare `SlotMemory`
  rings, which must be contiguous; isochronous TDs are one packet
  (service interval) each, with no Block Event Interrupt batching and no
  `XHCI_AVOID_BEI`/AMD PLL quirks; an isochronous error in the middle of a
  multi-TRB TD completes the TD at once (Linux waits for the final
  event); frame numbers are honoured only with HCCPARAMS1.CFC.
* No T4 (trace equivalence with Linux) yet.
