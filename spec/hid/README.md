# halos-hid (`hid`)

The transport-neutral half of HID: the codecs of the USB "Device Class
Definition for HID" 1.11 and the HID Usage Tables that mean the same over
USB, I2C, Bluetooth or virtio-input. Role `spec` (cohesion pass 4, D1):
pure codecs of one external specification, no device, no waiting, no
`Hal`. `#![no_std]`, no allocation, `#![forbid(unsafe_code)]`, depends
only on `halos-hw` (`ByteSource`).

A transport driver moves the bytes and frames them; this crate says what
they mean. `halos-i2c-hid` and `halos-usb`'s boot HID (its `hid` feature, which
re-exports these codecs) use it.

## Scope

| Module | Implemented | Spec / Linux |
|--------|-------------|--------------|
| `item` | `Items`: the report-descriptor item tokenizer (short items with 0/1/2/4 data bytes, long items, a truncated tail reported once); `Item::value`/`signed`; the main, global and local item tags and collection types | HID 1.11 §6.2.2.2–8; `hid_fetch_item`, `item_udata`/`item_sdata` |
| `report` | `ReportType` (input 1, output 2, feature 3, as USB's `wValue` and I2C-HID's command byte carry it); `ReportSizes::scan` (per type/id field bits through `Report Size`/`Count`/`ID`/`Push`/`Pop`, `Report ID 0` refused); `report_len` (data plus id when numbered), `max_report_len`, `buffer_size(framing)` (at least `HID_MIN_BUFFER_SIZE`) | `hid_parser_global`, `hid_report_len`, `hid_find_max_report` |
| `class` | `Request` (GET/SET_REPORT, GET/SET_IDLE, GET/SET_PROTOCOL as meanings, `usb()`/`from_usb` for USB's `bRequest`; I2C-HID maps them with `Opcode::for_request`); `Protocol` (boot/report); descriptor types `HID`/`REPORT`/`PHYSICAL`; `HidDescriptor::parse`/`to_bytes` with `usbhid_parse`'s `bNumDescriptors` fix-up and report-length bounds | HID 1.11 §6.2.1, §7.1–7.2; `HID_REQ_*`, `struct hid_descriptor` |
| `usage` | `Usage { page, id }` with `from_item` (extended 4-byte usages); the usage pages and the Generic Desktop and Digitizer usages a transport needs to recognise a device | HID Usage Tables 1.5; `HID_UP_*`, `HID_GD_*`, `HID_DG_*` |
| `boot` | `KeyboardReport` (8 bytes), `MouseReport` (3–4 bytes), LED bits, `KeyEvents::diff` (key transitions in `usb_kbd_irq` order), `USB_KBD_KEYCODE` (keyboard usage → Linux keycode), the boot interface subclass/protocol codes | HID 1.11 Appendix B; `usbkbd.c`, `usbmouse.c` |

Seeded from `halos-i2c-hid`'s `wire/rdesc.rs` (moved here) and
`halos-usb`'s `wire/hid.rs` (the class descriptor, requests and boot
reports; `halos-usb` re-exports them since Phase 4 of cohesion pass 4). What stays in the
transports: USB setup packets and the interface's extra-descriptor walk
(`halos-usb`), the 2-byte length framing, opcodes and registers of HID over
I2C (`halos-i2c-hid`).

## Verification

| Component | Tier | Evidence |
|-----------|------|----------|
| `item` | T3 | unit tests (tokenizer edges, signed extents); proptest `items_tile_the_input`; Kani `items_tile_the_input` (6 symbolic bytes) |
| `report` | T3 | unit tests (a mouse with three reports, scan errors, Push/Pop, buffer sizes); proptests `report_sizes_match_generated_fields` (descriptors generated from random field lists), `scan_never_panics`; Kani `scan_is_total` (one item, whatever came before), `scan_finds_a_report` and `scan_adds_a_field` (one field into any reports, the id byte is counted exactly when numbered), `class_codes_roundtrip` (report types) |
| `class` | T3 | unit tests (QEMU's keyboard descriptor and the fix-ups, request codes); proptest `hid_descriptor_roundtrip`; Kani `class_codes_roundtrip` (requests, protocols), `hid_descriptor_fixup` (a parsed descriptor's report length is 1..=4096 and `bNumDescriptors` agrees with `bLength`) |
| `usage` | T1 | unit test; proptest `usage_items` (short and extended items) |
| `boot` | T3 | unit tests (`usb_kbd_irq` diffing, rollover, mouse decode); proptests `diff_replays_to_new_state` (against a pressed-set model), `keyboard_roundtrip`; Kani `boot_reports_roundtrip`, `keyboard_keys_change_once`, `keyboard_events_append`, `keyboard_diff_transitions` (bounded, every event a real transition; assumes the boot layout: no 0xE0..=0xE7 usages in the key array), `mouse_report_total` (any length, five button bits) |

* Tests: 16 (11 unit, 5 property).
* Kani: `scripts/kani.sh -p hid` → 11 harnesses (the boot and descriptor ones came from
  `halos-usb`'s `proofs.rs` in Phase 5 of cohesion pass 4, beside the code
  they prove).

## Performance

`cargo bench -p halos-hid --bench codec` measures `rdesc_scan_mouse`
(sizing every report of an 83-byte descriptor; 122 ns when it lived in
`halos-i2c-hid`'s bench) and `boot_keyboard_diff` (not yet run here: the
cohesion pass builds benches without running them). Both run once per
device or per report, never per byte.

## Known gaps

* Sizes only: no field extraction, no usage-to-field mapping, no
  collection tree (`hid-core.c`'s `hid_parse_report` beyond what sizes a
  report). A report-protocol input layer is the next step.
* No physical descriptors, no `Delimiter` sets, no long-item semantics
  (none are defined).
* `USB_KBD_KEYCODE` maps to Linux input keycodes because the boot drivers
  report them; a non-Linux embedder uses the usage instead.
