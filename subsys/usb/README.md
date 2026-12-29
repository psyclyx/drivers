# halos-usb

A pure, verified, `no_std` reimplementation of the Linux USB core
(`drivers/usb/core`) and of the class drivers a machine needs to boot from
and type on a USB device, over [`halos-hw`](../../base/hw). No allocation, no
`unsafe`, no locks, no atomics. The core sits on a `HostController` trait
(Linux's `struct hc_driver` plus URBs); `halos-xhci`'s `hcd::XhciHost` (feature
`usb` of [`halos-xhci`](../../drivers/usb/xhci)) implements it over xHCI.
Features: `storage` (Bulk-Only class, pulls in `halos-scsi`) and `hid` (boot
HID class), both default; class crates use `default-features = false`.

## Scope

| Area | Implemented |
|------|-------------|
| Wire (`wire/`) | SETUP packet and every standard request; device, configuration, interface, IAD, endpoint, SuperSpeed companion descriptors; BOS (USB 2.0 extension, SuperSpeed, SSP, Container ID, PTM); strings with `usb_string_sub` fix-ups and UTF-16 → UTF-8; the hub class (USB 2 and SS hub descriptors, port/hub status and change words, every feature selector and class request); the HID descriptor with `usbhid_parse`'s count fix-up, boot keyboard/mouse reports, HID class requests, Linux's `usb_kbd_keycode[]`; the Bulk-Only CBW/CSW. |
| Configuration parsing (`config.rs`) | `usb_parse_configuration`/`_interface`/`_endpoint`/`_ss_endpoint_companion` as an allocation-free iterator of items and `Notice`s (each of Linux's `dev_notice`/`dev_warn` fix-ups is a variant): pre-scan with interface counting and IADs, duplicate altsettings and endpoints, reserved address bits, endpoint 0, `bInterval` and max-packet clamping per speed and type, eUSB2, the endpoint-ignore quirk, synthesised companions; `Configuration<I, E, R>` collects it at fixed capacity (R: raw bytes kept). |
| Quirks (`quirks.rs`) | `usb_quirk_list[]` (all 146 rows, Linux order), the interface list, the AMD resume list, `usb_endpoint_ignore[]`, `hub_id_table[]` hub quirks, `usb_detect_quirks` with the dynamic list XOR, persist policy. `Quirks` bits equal `USB_QUIRK_*`. |
| Hub driver (`hub.rs`) | Root and external hubs through one `Hub`: port status, SET/CLEAR_FEATURE, power on with the power-good delay, debounce, hot and warm reset with Linux's waits and retries, disable, TT clear, `hub_configure` (descriptor, port count checks, TT and multi-TT, power budget, hub delay, `update_hub_device`), `hub_activate(HUB_INIT)`, and the decisions of `port_event`/`hub_event` (change bits, EMI re-enable, over-current cool-down, SS.Inactive warm reset) and `hub_irq`. |
| Enumeration (`enumerate.rs`) | `hub_port_connect` (debounce, `PORT_INIT_TRIES` with the power cycle halfway, bus-powered hub check) and `hub_port_init` (both schemes with `use_both_schemes`, `get_bMaxPacketSize0`, ep0 fix-up, speed-change checks, SET_ISOCH_DELAY, BOS, LPM parameters and SET_SEL), descriptor reads with Linux's retries, `usb_choose_configuration`, `usb_new_device` → `configure`, SET_CONFIGURATION, SET_INTERFACE (with `NO_SET_INTF`), CLEAR_HALT, strings with the language table, disconnect. |
| LPM (`lpm.rs`) | `usb_device_supports_lpm`, the MEL/PEL/SEL arithmetic of `usb_set_lpm_parameters`, the SET_SEL payload, USB 2 hardware LPM policy. |
| HID boot (`class/hid.rs`) | `usb_kbd_probe`/`usb_mouse_probe` matching, start (SET_PROTOCOL boot, SET_IDLE 0), the report transfer, `usb_kbd_irq`'s key diff and status handling, LEDs via SET_REPORT, mouse reports. |
| Mass storage (`class/storage.rs`) | `usb_stor_Bulk_transport` (CBW, data stage, CSW with the zero-length and stall retries, tag/status/learnt-signature checks, the INQUIRY/READ CAPACITY residue heuristic, babble), `interpret_urb_result` (stall → CLEAR_HALT), `usb_stor_Bulk_max_lun`, `usb_stor_Bulk_reset` run automatically on a transport error; the transport-relevant `US_FL_*` flags. SCSI commands are built and decoded with [`halos-scsi`](../../spec/scsi) (`scsi`, a direct dependency): `BulkOnly::execute` takes a `scsi::Command` and derives the data stage's direction and length from it; the residue heuristic keys on `scsi::opcode`. |
| Port machine (`port.rs`) | `hub_port_connect` as a synchronous state machine: `hub_port_debounce` (`Debounce`, timed on the caller's clock, so the 2 s window is a deadline the caller holds) and the `PORT_INIT_TRIES` attempts with the power cycle halfway (`PortMachine`, `Action`); `enumerate::port_connect` is the async wrapper. |
| Host contract (`host.rs`) | `HostController` with the narrowest bounds (`H: Sleep + Barrier + Diag` for control, `B: Barrier` for the data path), `impl HostController for &mut HC`, lossless completion queues (`poll -> Polled`, `Backpressure` instead of dropping), `cancel_transfer` (one URB), `TransferFlags::ZERO_PACKET`, and the halt-on-error rule (documented on the trait: a Stall/TransactionError/Babble halts a bulk or interrupt endpoint until its owner clears it). |
| Host extensions (`host.rs`) | Additive `HostController` methods with `Unsupported` defaults: `alloc_streams`/`free_streams`/`submit_stream` (`usb_alloc_streams`, `urb->stream_id`) and `submit_isoch` (one `iso_frame_desc` per call, `IsochStart::Asap` or a frame) + `frame_number`. Implemented by `XhciHost` and by `halos-usb-model`'s host. The class drivers that use them are separate crates: [`halos-usb-uas`](../../drivers/storage/usb-uas), [`halos-usb-audio`](../../drivers/sound/usb-audio); [`halos-usb-ncm`](../../drivers/net/usb-ncm) uses bulk and interrupt only. |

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
src/host/offload.rs    IsochOffload trait, IsochRing
src/hub.rs        Hub (root and external), PortEvent, HubEvent
src/enumerate.rs  Device, port_connect/port_init, configure, set_configuration, ...
src/class/        hid.rs (BootInterface, Keyboard), storage.rs (BulkOnly)
src/port.rs       PortMachine, Debounce (sync hub_port_connect)
src/ctrl.rs       Config { timeouts: Timeouts::LINUX, retries, policy }
src/proofs.rs     Kani harnesses
tests/            enumerate, hid, storage, properties, host, send (halos-usb-model; the xHCI host's tests live in halos-xhci)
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

`halos-usb` has no PCI identity, so there is no `Config::for_pci`; the
host controller below it has one. `Config::LINUX` is used as is; tests
shorten only the 6 s storage reset settle.

For hardware with an independent DMA producer, `host::IsochOffload`
lends an idle isochronous ring. `host::IsochRing` describes the
controller-visible range and endpoint. Before mapping the range,
check `mapping()` and `matches()`. Keep the host, slot, endpoint
and event consumer reserved. Stop the producer and drain its events
before reclaiming the endpoint. A cancelled reclaim retains the loan.

`Topology::valid` checks nonzero route nibbles, parent port, TT and
handle ranges. A device may occupy the tier below the fifth external
hub. Linux `hub_probe` rejects another hub there. The host controller
must check root port limits before programming its hardware.
`Topology::child` passes the original high-speed translator and port
through intermediate full-speed hubs. `Hub::clear_tt_buffer` selects
TT 1 on single-TT hubs and the downstream port on multi-TT hubs.
Hub bitmaps cover ports 1 through 31. The root hub exposes at most 31.

After Enable Slot, `Hub::pending` retains a newly allocated handle
through the descriptor reads, the reset on the default address and the
bus-power check. A failed initial probe releases it before a retry.
Resetting a known device leaves its handle with the caller. After
cancelling enumeration keep the same hub, HCD and scratch buffer.
Finish `Hub::release_pending` before recycling the DMA memory or retry
enumeration with that hub. Its next attempt performs this cleanup.
If the HCD itself requires reset, keep everything mapped through reset
and rebuild the hub. A failed `disconnect` preserves the attachment so
the caller can retry. `host::control_fits` validates the `wLength` DMA
extent, and descriptor reads reject undersized scratch storage before
publishing a request.

The default build depends on `halos-hw` and `halos-scsi` (pure codecs with no
dependency beyond `halos-hw`, shared with `halos-virtio` and `halos-ufs`), for
the mass-storage class's SCSI commands (feature `storage`). With
`--no-default-features` it depends on `halos-hw` alone.

## Verification

| Component | Tier | How |
|-----------|------|-----|
| `wire::ch9`, `bos`, `string`, `hub`, `hid`, `bot` | T0 T1 T3 | proptest round trips and totality for every descriptor and report (`wire::hid`, feature `hid`, is the class requests' setup packets and `find_in_extra`; its boot reports, key diffing and HID descriptor are `halos-hid`'s, re-exported, and proved there: `hid_descriptor_fixup`, `keyboard_diff_transitions`, `mouse_report_total` moved to `spec/hid/src/proofs.rs` in Phase 5 of cohesion pass 4); Kani: `setup_packet_roundtrip`, `ep0_max_packet_total`, `endpoint_descriptor_roundtrip`, `bulk_endpoint`, `device_descriptor_prefix`, `hub_descriptor_total`, `string_descriptor_length`, `cbw_roundtrip`, `cbw_new_keeps_cdb`, `csw_roundtrip` |
| `config` | T0 T1 T2 T3 | unit tests for each Linux fix-up; proptest: random blobs never panic and every kept interval/max-packet is legal; Kani: `interval_fixup_in_range`, `fls_matches_definition`, `maxpacket_limits_sane`; every scenario parses real blobs |
| `quirks` | T0 T1 | table count and order against `quirks.c` (146 rows, its 4 out-of-order rows kept), spot checks, bit numbers |
| `lpm` | T0 T1 T3 | arithmetic against hand-computed `hub.c` values; proptest monotonicity; Kani: `set_sel_payload_bounds` |
| `host::Topology`, `host::IsochRing`, `ctrl::EnumPolicy` | T0 T1 T3 | `route_string_nibbles`, `external_hub_route_is_bounded`, `external_ring_target_and_extent`, `scheme_choice` |
| `hub`, `enumerate` | T0 T2 | 14 scenarios against `halos-usb-model`: every speed on root ports, ep0 fix-up, SuperSpeed BOS/old scheme, devices behind an external hub (route strings, TT, hub port power), stalled descriptor retry, enable/address failures, retries exhausted, vanished host, disconnect/reconnect, over-current, strings; the port machine: proptest of `Debounce` against Linux's step-counted loop, proptest of the attempt/power-cycle schedule, a scenario driving it by hand while another device's transfers run (`tests/host.rs`), Kani `port_machine_attempts_bounded`, `debounce_poll_within_deadline` |
| `class::hid` | T0 T1 T2 T3 | 4 scenarios (start requests, LEDs, report → key events, transaction error → resubmit, cancel, disconnect, boot mouse); proptest over random report sequences through the model: events replay to the last report |
| `class::storage` | T0 T1 T2 | 11 scenarios (max LUN incl. stall and `SINGLE_LUN`, INQUIRY, READ CAPACITY, READ/WRITE(10), CHECK CONDITION + REQUEST SENSE, CSW stall, zero-length CSW, data-stage stall, wrong tag and phase error → reset recovery, bogus residue → `IGNORE_RESIDUE`, unplug, short iobuf); unit tests of the CSW rules; proptest: random block I/O matches a shadow disk |
| `host` contract, `DescriptorHeaders`, `common_endpoints`, `Configuration::raw` | T0 T1 T2 T3 | model scenarios: a full completion queue is `Backpressure` and nothing is lost, one transfer cancelled while the others complete, a borrowed host, raw configuration bytes walked for the HID descriptor, `Hub::irq` as `HubIrq`; proptests of `DescriptorHeaders` against `DescriptorIter` and against `cdc_parse_cdc_header`'s loop; Kani `descriptor_headers_in_range`; `Send` of the main control futures (`tests/send.rs`) |
| Fences, syncs, surprise removal (cohesion pass 4, P4-e) | T2 | `tests/audit.rs`: `probe::audit::{fences, sync}` over hub and device enumeration, a Bulk-Only disk (max LUN, INQUIRY, READ CAPACITY, WRITE then READ back) and a boot keyboard (start, LEDs, a report), on the model host, which fences and rings a doorbell register for every transfer it is handed, as an HCD does (one 64-bit write: the transfer's bus address and length, which `usb_model::published` turns into the range `audit::sync(..).publishing(..)` checks reads against). `tests/gone.rs`: `ModelHost::vanish_after(k)` (the model host's `probe::fault::GoneAfter`) for every one of the path's host operations; every run ends Gone, none panics or hangs (each step bounded by `Sim::run_within(usb_model::sweep::HANG, ..)`) |

45 unit tests and 50 integration tests (14 enumerate, 2 offload, 4 hid, 11
storage, 3 properties, 7 ownership, 6 host, 1 send, 1 audit, 1 removal sweep) pass
under `cargo nextest run -p halos-usb -p halos-usb-model`. (84 before Phase 4
of cohesion pass 4: the boot-report tests went to `halos-hid` with the code,
`transfer_kind_agrees_with_during` and the audit and sweep came. Before the
pass: 72, plus the 6 xHCI scenarios that now live in `halos-xhci`'s
`tests/hcd.rs`.)

### Cohesion pass 4, Phase 4: audit and surprise-removal findings

* **BOT: a written but unsynced byte.** `BulkOnly::command` wrote the
  32nd CBW byte (`iobuf[31] = 0`) for every command but synced and sent
  31 unless `US_FL_BULK32`, so the fence before the bulk OUT published a
  CPU write no `sync_for_device` covered. Linux's
  `usb_stor_Bulk_transport` writes it only under `US_FL_BULK32`; so does
  this crate now (found by `tests/audit.rs`).
* **`transfer_msg` hid a dead host behind a timeout.** After its bound
  it cancels the transfer and returned `Timeout` whatever the cancel
  said. Linux's `usb_start_wait_urb` maps only the kill's `-ENOENT` to
  `-ETIMEDOUT`; a URB given back because the host died (`-ESHUTDOWN`)
  or the device left reports that. It now returns the cancel's
  `ControllerGone`/`Disconnected` (found by `halos-xhci`'s removal sweep,
  which is its regression test: the model host here completes transfers
  `ControllerGone` itself).
* `TransferError::kind()` classifies a status the way
  `TransferError::during` does (`Gone` only for a dead controller).
* `Configuration`'s raw size is the caller's: `enumerate::configure`,
  `set_configuration`, `set_interface` and the class `probe`s are generic
  over `R` (`configure::<_, _, _, I, E, R>`; a binding of type
  `Configuration<I, E, R>` infers it).
* The HID boot code is `halos-hid`'s (`wire::hid` keeps the USB setup
  packets and `find_in_extra`); feature `hid` brings it in.
* `halos-usb-model`: the Bulk-Only disk (and the UAS disk) answer every
  CDB through `halos-scsi-model` (no power-on unit attention, as before);
  `ModelHost::vanish_after`/`ops` and `usb_model::sweep` for removal
  sweeps; a fence and a doorbell write per transfer handed over; host
  operations refuse with `ControllerGone` once gone (address, configure,
  reset, cancel, streams and reset-endpoint did not before);
  `reset_endpoint` is logged.

### Cohesion pass 4, Phase 5

* `usb_model::sweep::run_bounded` is gone: sweeps bound each step with
  `sim::Sim::run_within(HANG, ..)`.
* The model host's doorbell carries the transfer's range (address in the
  low 32 bits, length in the high 32 bits of one 64-bit write) and
  `usb_model::published` decodes it, so a class driver's audit can apply
  the DMA API's per-buffer read rule (`halos-btusb` does).
* Every control-plane host operation of the model is in `UsbModel::log`
  (`ep0-max-packet`, `update-hub`, `reset-device` were missing; names are
  hyphenated: `reset-endpoint`, `cancel-transfer`).
* The UAC descriptors of `usb_model::audio` are built with the `ch9`
  types and the driver's descriptor codes instead of byte literals (same
  bytes).

Future sizes (debug build, `tests/send.rs`, over `NopHal` and a host that
answers at once): `enumerate::port_connect` 1416 bytes, `Hub::activate`
368, `host::transfer_msg` 384. All are `Send` when the host and buffers are.

T0: `#![forbid(unsafe_code)]`, clippy pedantic clean with default and no
features, builds for `wasm32-unknown-unknown` and `x86_64-unknown-none`. The core, the model and the simulator also build
for `wasm32-wasip1` and run under wasmtime
(`subsys/usb/model/examples/usb_wasm_demo.rs`: a hub with a keyboard
and a disk behind it, INQUIRY, READ(10), one key).

Miri: `PROPTEST_CASES=8 MIRIFLAGS=-Zmiri-disable-isolation miri test -p
halos-usb --lib` is clean (42 tests).

`scripts/kani.sh -p halos-usb` covers 23 harnesses in `src/proofs.rs`,
including `control_data_stage_within_segment` and
`transaction_translator_inherited`.
The related HID proofs live in `halos-hid`.

The model (`halos-usb-model`) is an HCD-level model: it implements
`HostController` itself (root ports with power, reset timing, enable,
over-current and change bits; slots bound to route strings through
external single-TT, multi-TT and SuperSpeed hubs; host-side endpoint halt after a stall; NAKing interrupt
endpoints) inside a `sim::Sim`, so the virtual clock drives resets
and every data stage moves through bus memory. Its devices (hub, boot
keyboard/mouse, Bulk-Only disk with a RAM disk and the SCSI commands a
host uses at bring-up) build every descriptor and reply from the
specifications; only SETUPs and CBWs are decoded with this crate's `wire`
module. Faults: `ModelHost::inject(Fault)`, per-device `DeviceFaults`,
`ModelHost::vanish()`.

QEMU (`scripts/qemu-run.sh`, scenario `usb_storage_and_keyboard` in
`harness/scenarios/src/usb.rs`, feature `usb`): on bare-metal
aarch64 against `qemu-xhci`, using only `halos-xhci` + `halos-usb`, the root
hub is activated, a SuperSpeed `usb-storage` (port 1) and a high-speed
`usb-kbd` (port 6) are enumerated and configured, the disk answers
GET_MAX_LUN, INQUIRY ('QEMU' 'QEMU HARDDISK' '2.5+'), READ CAPACITY
(32768 × 512) and a WRITE(10)/READ(10) round trip on LBA 1, and the
keyboard gets SET_PROTOCOL, SET_IDLE, LEDs on and off, and one pending
report transfer that is then cancelled. PASS in about 0.5 s.

Streams and isochronous transfers over `XhciHost` run against QEMU in
`harness/scenarios/src/usb_classes.rs` (feature `usb-classes`):
`usb_uas_streams` on a second `qemu-xhci` with `usb-uas` + `scsi-hd`
(`halos-usb-uas` allocates 4 streams on each of the status, data-in and
data-out pipes from 16 spare rings; INQUIRY, READ CAPACITY, WRITE(10), then
two READ(10)s in flight on streams 1 and 2; streams freed at unbind; about
0.3 s), and `usb_audio_playback` with `usb-audio` on the first controller
(`halos-usb-audio` opens 48 kHz stereo S16 and plays 60 one-packet
isochronous TDs in 60 ms with no errors; about 0.8 s). The UAS controller
has one slot of 20 rings because an `XhciHost` is held by value (about
38 KiB at that size) on a 256 KiB bare-metal stack.

## Performance

`cargo bench -p halos-usb --bench datapath`, release profile (LTO fat,
codegen-units 1), against `hw::NopHal` with `HostDma` memory, per
operation. Measured before cohesion pass 4 and not re-run since:

| Bench | Time | What |
|-------|------|------|
| `kbd_report` | 22 ns | boot keyboard report from DMA memory to key events (`sync_for_cpu`, decode, `usb_kbd_irq` diff) |
| `bot_cbw` | 20 ns | a `scsi::Command` READ(10) (opaque to the optimiser) wrapped in a CBW, written into the iobuf and handed to the device (12.8 ns before the switch to `halos-scsi`, when the bench passed a raw 10-byte CDB slice; the difference is the opaque 24-byte `Command` and its runtime CDB length) |
| `bot_csw` | 5.6 ns | CSW read back and judged (tag, signature, residue rules) |
| `hub_status` | 1.4 ns | GET_STATUS(port) reply decode |
| `config_parse_storage` | 173 ns | control path: a 32-byte mass-storage configuration |
| `config_parse_composite` | 287 ns | control path: keyboard + mouse + storage with an altsetting |

The per-transfer cost of the host underneath is `halos-xhci`'s (see its
README). Numbers from one run on the development machine; they move a
few percent run to run.

## Integrating

```text
host  = xhci::hcd::XhciHost::new(ctrl, cmd_ring, intr0, dcbaa, slot_memory, TRBS_PER_SEGMENT)   // or your HCD
root  = Hub::root(&host)
bits  = root.activate(&mut host, hal, &cfg, &mut scratch).await?
for each port in bits / host.take_port_changes():
    ev = root.port_event(&mut host, hal, &cfg, &mut scratch, port, pending).await?
    if ev.connect_change:
        Connect::Device(mut dev) = enumerate::port_connect(&mut root, &mut host, hal, &cfg, &mut scratch, port, ev.status, ev.change).await?
          (or drive PortMachine::connect(now, &cfg, root.power_on_good_delay(&cfg), ev.status, ev.change)
           yourself: Poll{at} -> port_status at `at`, Init{attempt} -> port_init, PowerOff/On -> port power)
        config = enumerate::configure::<_, _, _, 8, 16>(&mut host, hal, &cfg, &mut dev, &mut scratch).await?
        hub:      Hub::configure(..).await?.activate(..).await?  and service its ports the same way
        keyboard: k = BootInterface::probe(&config, 0)?; k.start(..).await?; k.submit(..)?
                  on completion: keyboard.report(&bytes) -> KeyEvents; resubmit_after(&status)
        disk:     s = BulkOnly::probe(&config)?; s.get_max_lun(..).await?
                  s.command(.., lun, &cdb, Data::In(seg)).await? -> CommandStatus
data path: match host.poll(hal) { Polled::Backpressure => take every completion, then poll again, .. }
halted endpoint (Stall): enumerate::clear_halt(..); (TransactionError/Babble): host.reset_endpoint(..)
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
* Hub port handling: only `hub_port_connect` (debounce and attempts) is
  a sync machine; `hub_port_reset`'s wait loop and `port_init` stay
  `async` (they are one device's sequence of requests).
* The xHCI host's gaps are in `halos-xhci`'s README.
* No T4 (trace equivalence with Linux) yet.
