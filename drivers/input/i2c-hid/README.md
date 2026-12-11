# pure-i2c-hid

A pure, verified, `no_std` driver for HID over I2C (Microsoft's "HID over
I2C Protocol Specification" 1.0; ACPI `PNP0C50`/`ACPI0C50`, devicetree
`hid-over-i2c`): the touchpads, touchscreens, keyboards and sensor hubs of
most laptops. It is the hardware knowledge of Linux
`drivers/hid/i2c-hid/i2c-hid-core.c` (descriptor fetch and validation,
the reset handshake, power commands with their retries and delays, the
report-descriptor fetch with its reset-and-retry, input framing with its
length quirks, `GET_REPORT`/`SET_REPORT`/output reports, suspend/resume,
the quirk table) as plain values, without the kernel. No allocation, no
locks, no atomics, no `unsafe`.

It is a **client** driver: generic over `B: i2c::I2c` handed in by
`&mut` on every call, so the same `I2cHid` value runs over any adapter.
The tests run it over the ideal `i2c_model::SimI2c` and over the
Synopsys DesignWare controller (`pure-i2c-designware` driving
`pure-i2c-designware-model`).

**Model-only.** QEMU emulates no HID-over-I2C device, so there is no
`boot-qemu` scenario; the device side is `drivers/input/i2c-hid/model`, a
`i2c_model::Target` written from the spec.

The crate builds for `wasm32-unknown-unknown` and `x86_64-unknown-none`;
`drivers/input/i2c-hid/model/examples/i2c_hid_wasm_demo.rs` runs the whole
bring-up, three input reports and a feature-report round trip under
`wasm32-wasip1`.

## Scope

| Implemented | Where |
|-------------|-------|
| `HidDesc` = `struct i2c_hid_desc` (all 14 fields, decode over `hw::ByteSource`, encode), `validate` (`bcdVersion` 1.00 then `wHIDDescLength` 30, Linux's order), `report_desc_len` (0 or > `HID_MAX_DESCRIPTOR_SIZE` rejected) | `wire/desc.rs` |
| `Opcode` (`I2C_HID_OPCODE_*`, and `Opcode::for_request(hid::Request)`), `PowerState`, `Command` = `i2c_hid_encode_command` (2 bytes, or 3 with the `0xF` escape when `report_id >= 15`) and its device-side `decode`; request builders: `command_request` (`RESET`, `SET_POWER`), `get_report_request` (`[cmd reg][cmd][data reg]`), `format_report` = `i2c_hid_format_report`, `set_report_request`, `output_report_request`, with their exact lengths | `wire/cmd.rs` |
| Input framing: `classify` = `i2c_hid_get_input`'s length rules (0 = reset ack/empty, `0xffff` with `BOGUS_IRQ`, out-of-range dropped or clamped with `BAD_INPUT_SIZE`), `read_size` = `min(wMaxInputLength, bufsize)` | `wire/input.rs` |
| Report lengths with the 2-byte length field over `pure-hid`'s `ReportSizes`: `wire_len` (`i2c_hid_get_report_length`), `max_wire_len` (`i2c_hid_find_max_report`), `buffer_size` (`i2c_hid_start`'s). The report-descriptor tokenizer and sizes themselves, `ReportType` and `HID_MIN_BUFFER_SIZE` moved to `pure-hid` (`spec/hid`) | `wire/input.rs` |
| `Quirks` (`I2C_HID_QUIRK_*`, Linux bit numbers), `i2c_hid_quirks[]` (13 rows, `HID_ANY_ID` as `None`), `lookup` = `i2c_hid_lookup_quirk` (last matching row wins) keyed on the descriptor's `HidId` | `quirks.rs` |
| `I2cHid`: `new` (no I/O), `detect` (`i2c_hid_probe_address`, with the 400 µs wake retry), `fetch_descriptor` / `use_descriptor` (DMI override path) + the quirk set resolved once with the descriptor, `identify` = `__i2c_hid_core_probe`, `State` (`Attached`, `Identified`, `Resetting`, `On`, `Asleep`; `hw::staged!`, transitions through `lifecycle::enter`), `set_power` (ON retried after 400 µs, 60 ms settle), `start_reset`/`finish_reset`/`reset` (`RESET_PENDING`, 1000 ms acknowledgement wait, `NO_IRQ_AFTER_RESET` 100 ms, `NO_WAKEUP_AFTER_RESET`, clean-up to SLEEP when `RESET` fails), `parse` (reset with `tries = 3` and 1 s back-off, then the report descriptor), `start` (`RE_POWER_ON`), `on_input` (sync), `read_input`, `poll_input`, `get_report` (id check), `set_report`, `output_report` (`-ENOSYS` without an output register), `suspend` (`NO_SLEEP_ON_SUSPEND`), `resume` (`DELAY_WAKEUP_AFTER_RESUME`, `RESET_ON_RESUME`), `shutdown`; `Config` with `Timeouts::LINUX` (the reset-ack wait a `Bound`) and `Retries::LINUX` (`reset` 3, `wake` 1: every Linux retry count is configuration); the devicetree `Board` table and `board_for` | `ctrl.rs` |
| `Error<E> = hw::Error<Vocab<E>>`: `Timeout { waiting_for: Wait, timeout }`, `Gone` (every adapter `NoAck`), `Invalid`, `Unsupported`, `Device(Fault<E>)` with `Fault::{Bus(E), Descriptor, ReportIdMismatch}`; the label tables come from `hw::errors!`, the vocabulary is generic over the adapter's error; `i2c::BusError` through `FaultKind` | `error.rs` |

### Linux files covered

* `drivers/hid/i2c-hid/i2c-hid-core.c`: everything that talks to the
  device: `i2c_hid_quirks[]`, `i2c_hid_lookup_quirk`,
  `i2c_hid_probe_address`, `i2c_hid_xfer`, `i2c_hid_read_register`,
  `i2c_hid_encode_command`, `i2c_hid_get_report`, `i2c_hid_format_report`,
  `i2c_hid_set_or_send_report`, `i2c_hid_set_power_command`,
  `i2c_hid_set_power`, `i2c_hid_start_hwreset`, `i2c_hid_finish_hwreset`,
  `i2c_hid_get_input`, `i2c_hid_get_report_length`,
  `i2c_hid_find_max_report`, `i2c_hid_get_raw_report`,
  `i2c_hid_output_raw_report`, `i2c_hid_parse`, `i2c_hid_start`'s buffer
  size, `i2c_hid_fetch_hid_descriptor`, `i2c_hid_core_suspend`,
  `i2c_hid_core_resume`, `__i2c_hid_core_probe`,
  `i2c_hid_core_register_hid`'s `RE_POWER_ON`, `i2c_hid_core_shutdown`.
  Not the `hid_device`/`hid_ll_driver` plumbing, IRQ registration, the
  DRM panel-follower machinery or PM callbacks.
* `drivers/hid/i2c-hid/i2c-hid-acpi.c`, `i2c-hid-of.c`,
  `i2c-hid-of-elan.c`, `i2c-hid-of-goodix.c`: only what the caller must
  supply: the descriptor register (`Config::hid_desc_register`) and the
  power-sequencing delays (`ctrl::BOARDS` for the hard-coded ELAN, FocalTech,
  Ilitek, Parade and Goodix chips).
* `drivers/hid/hid-ids.h`: the ids the quirk table names.
* `include/uapi/linux/hid.h` `HID_MAX_DESCRIPTOR_SIZE`,
  `include/linux/hid.h` `HID_MIN_BUFFER_SIZE`.

Decisions and deviations, each deliberate:

* **`Gone` is `NoAck`.** On I2C the only sign of a device that has gone
  (powered off, unplugged, hung) is an address NAK, so every adapter
  error whose `bus_kind()` is `ErrorKind::NoAck` becomes `Error::Gone` and
  the adapter's detail is dropped; all other adapter errors are
  `Error::Device(Fault::Bus(E))`.
* **Quirks are resolved once.** The quirk set is fixed when the
  descriptor is known (the configured set, or the table row for its
  vendor/product) and never changed after.
* **Ignored results are reported.** Where Linux discards a result (the
  `SET_POWER SLEEP` after a failed `RESET`, input reads during the reset
  wait) the driver passes it to `hw::ignore`, an `Event::Ignored` for an
  observing caller.
* **The interrupt line is the caller's.** Linux sleeps on a wait queue
  its threaded IRQ handler wakes; here the reset wait and `poll_input`
  poll the caller's `Attn` probe every 1 ms (`Timeouts::reset_ack.poll`,
  `input_poll`: ours, not Linux's) and read the input register when it is
  asserted. `Polled` reads on every poll; because a reset acknowledgement
  and an idle device both answer length 0, a reset with no line takes the
  `NO_IRQ_AFTER_RESET` path (100 ms, then one read to drain the ack).
* **The reset wait reads into 64 bytes on the stack**
  (`HID_MIN_BUFFER_SIZE`), exactly what Linux reads before `i2c_hid_start`
  grows its buffers; on resume with `RESET_ON_RESUME` Linux would read its
  full buffer. A report arriving during a reset is discarded either way.
* **A reset that is never acknowledged is not an error**, as in Linux
  (warn, clear `RESET_PENDING`, power on): `ResetAck::TimedOut` says so.
* **`started` is not tracked**: Linux drops reports before `open`; here
  every report read is returned and delivering it is the caller's call.
* **Buffers are the caller's.** The input buffer's length plays
  `bufsize`; `get_report` reads into the caller's buffer and moves the
  report to its front; `set_report`/`output_report` build the request in
  caller scratch (`Invalid::BufferTooSmall` names the size).
* `classify` with a read size below 2 and `BAD_INPUT_SIZE` reports
  `Incomplete` (Linux would underflow `ret_size - 2`), and
  `i2c_hid_get_report_length` of a zero-bit report is 0 data bytes (Linux
  underflows `(size - 1) >> 3`).
* `SET_IDLE`/`GET_IDLE`/`SET_PROTOCOL` opcodes are encodable but have no
  methods: Linux's core never sends them.
* Quirks are keyed on a local `HidId { vendor, product }`, not
  `hw::PciId`: the ids come from the HID descriptor, not PCI.

## Layout and ownership

```text
src/lib.rs        crate docs: layers, ownership, concurrency contract, waiting, Lifecycle, kernel wiring
src/wire/         desc.rs (HidDesc), cmd.rs (Opcode, PowerState, Command, request builders),
                  input.rs (Frame, classify, read_size, wire_len, buffer_size)
src/quirks.rs     Quirks, HidId, I2C_HID_QUIRKS, lookup
src/ctrl.rs       Config, Timeouts, Board/BOARDS/board_for, Attn/Polled, State, I2cHid, Input, ResetAck
src/error.rs      Error<E> = hw::Error<Vocab<E>>, Fault<E>, Wait, Invalid, Unsupported
src/proofs.rs     Kani harnesses (cfg(kani))
tests/            scenarios.rs, prop.rs (SimI2c), designware.rs (DesignWare controller + model), send.rs
benches/          criterion: codecs, sync input entry, reads over SimI2c with NopHal
```

```text
caller owns: the adapter B: I2c (by &mut per call), the ATTN line (an Attn probe),
             rails / reset GPIO / their delays, every buffer
I2cHid       address (i2c::Client), Config, HidDesc + resolved Quirks, State
  ├─ new(client, cfg)                         attach: validate, no bus access
  ├─ detect / identify / fetch_descriptor / use_descriptor   async / sync
  ├─ parse / reset / start_reset / finish_reset  async, wait on Attn
  ├─ set_power / start / suspend / resume / shutdown
  ├─ read_input / poll_input (async), on_input (sync, never waits)
  └─ get_report / set_report / output_report
wire::*      pure encode/decode usable without the driver
```

Concurrency: every operation takes `&mut self` and `&mut B`; Linux's
`cmd_lock` and `reset_lock` are the caller's `&mut`. There is no DMA and so
no fence: the adapter owns the bus traffic.

## Verification

Tiers per `ARCHITECTURE.md`. T0 (forbid unsafe, pedantic clippy clean,
wasm32 and `x86_64-unknown-none` builds) holds for the whole crate.

| Component | Tier | Evidence |
|-----------|------|----------|
| `wire::desc` | T3 | unit tests; proptest `desc_roundtrip` (decode/encode over all bytes, validation vs a reference); Kani `desc_roundtrip_and_validate` (every 30-byte input) |
| `wire::cmd` | T3 | unit tests (Linux's bytes); proptests against a transcription of `i2c_hid_encode_command`/`i2c_hid_format_report` (`command_matches_linux_and_decodes`, `command_decode_any_bytes`, `requests_match_linux`, `format_report_matches`); Kani `command_encode_decode_roundtrip`, `command_decode_total`, `fixed_requests_layout`, `format_report_exact`, `set_report_request_exact` |
| `wire::input` | T3 | unit tests; proptests `classify_matches_linux`, `read_size_is_the_min`; Kani `classify_is_in_bounds` (every length, read size, quirk), `read_size_is_min` |
| `wire::input` lengths | T3 | proptest `wire_lengths_add_the_length_field` (descriptors generated from random field lists); Kani `wire_lengths_are_total` (4 symbolic bytes), `class_requests_have_opcodes`. The tokenizer and size scan are `pure-hid`'s, verified there |
| `quirks` | T1 | unit test of rows and bits; proptest `quirk_lookup_is_last_match` against a reference loop (a Kani harness would restate the loop) |
| `ctrl` (sequences) | T2 | 34 scenario tests over `SimI2c`: attach touches nothing, descriptor fetch (bytes on the bus), absent device → `Gone` after two probes 400 µs apart, sleepy part answering the second probe, bad version/length/report-descriptor length, operations before the descriptor refused, reset handshake (SET_POWER ON, RESET, ack read, SET_POWER ON; 60+5+60 ms), no ack → `TimedOut` after 1000 ms, `NO_IRQ_AFTER_RESET` (Hantick row) → 100 ms, slow reset within/beyond the bound, `NO_WAKEUP_AFTER_RESET` (ELAN), report descriptor read after the reset, too-small buffer, parse retry after a failed reset (1 s back-off), parse giving up after 4 attempts with SLEEP clean-up each time, input reports in order and the line dropping, read size capping, reset ack in the input stream, the sync entry, bogus length dropped vs clamped (`BAD_INPUT_SIZE`, Legion Y720 row), `BOGUS_IRQ` storm with and without the quirk, `GET_REPORT` with short and escaped ids (bus bytes), truncation, wrong id → `ReportIdMismatch`, `SET_REPORT` and output reports (bus bytes, model storage), no output register → `Unsupported`, power sleep/wake with the 400 µs retry, suspend/resume quirks (Cirque, ALPS, Goodix), `RE_POWER_ON` (QTEC), vanish → `Gone`, adapter errors passed through, polled mode, descriptor override, devicetree boards, shortened timeouts, lifecycle transitions reported as events; `on_input` also Kani `on_input_is_total` |
| whole client over a real controller | T2 | 2 tests (`tests/designware.rs`): bring-up, three input reports, escaped-id feature round trip, sleep; reset and vanish, all through `pure-i2c-designware` and its model |
| audits | T2 | 3 tests (`tests/audit.rs`) over the client on `pure-i2c-designware` and its model: `probe::audit::fences`/`sync` clean against `DW_IC` over controller init, bring-up and an input report; surprise removal of the controller's registers (`probe::fault::Removal`, `Sim::run_within`) at each of the 1622 accesses of that run ends `Gone` or `Ok` with no lost read; regression `a_vanished_adapter_is_gone_not_a_bus_fault` |
| end to end | T1 | proptests `random_reports_through_the_model` (random `wMaxInputLength` and report sequences), `set_get_roundtrip` (any type/id/data) |

* Tests: 61 (6 unit, 35 scenario, 11 property, 2 DesignWare, 3 audit, 1 `Send` check, 2 model). Two unit tests and two property tests of the report descriptor moved to `pure-hid` with the code.
* Kani: `scripts/kani.sh -p pure-i2c-hid` → 11 harnesses, 11 verified, 0 failures (slowest `wire_lengths_are_total`; the rest under 5 s).
* Miri (before cohesion pass 4, not re-run): the unit and scenario tests (42) passed under `miri test` (`MIRIFLAGS=-Zmiri-disable-isolation`).
* T4 (trace equivalence with Linux) is not claimed: the scenarios assert
  Linux's byte sequences and delays, but no Linux trace was captured.

## Performance

`cargo bench -p pure-i2c-hid --bench datapath`, release profile, x86_64,
`hw::NopHal`, on a machine shared with other builds; measured before
cohesion pass 4 and not re-run since:

| Benchmark | Time | Meaning |
|-----------|------|---------|
| `hid_desc_decode` | 6.1 ns | 30-byte descriptor decoded from a slice |
| `command_encode` | 5.4 ns | a `GET_REPORT` command with an escaped id |
| `set_report_request_8` | 7.0 ns | a full `SET_REPORT` request with 8 data bytes built |
| `input_classify` | 4.8 ns | `i2c_hid_get_input`'s length decision |
| `on_input_report` | 5.2 ns | the sync interrupt entry on a 6-byte frame |
| `read_input_simi2c` | 56 ns | a whole input read: driver + `SimI2c` + model + `TargetBus` (upper bound on the driver's share) |
| `get_report_simi2c` | 116 ns | a whole `GET_REPORT` with an escaped id, same stack |

Control futures (`tests/send.rs`, debug build; `Send` over
`pure-i2c-designware` on `hw::testing::PresetMmio` with `NopHal`, so the
sizes include the adapter's transfer future): `identify` 1320 bytes,
`parse` 1656 bytes, `read_input` 1248 bytes.

A real input read is bounded by the bus: 6 bytes plus address at 400 kHz
is about 170 µs.

## Integrating

The caller implements `Sleep + Diag` (clock, sleep, logs) and supplies an
adapter (`pure-i2c-designware`'s `Controller`, or any `i2c::I2c`).
Discovery is the caller's: the address and the descriptor register come
from ACPI (`PNP0C50` `_DSM`) or devicetree (`hid-descr-addr`, or
`ctrl::board_for(compatible)`), as does the interrupt line.

1. Power the device (rails, reset GPIO, `Board` delays).
2. `I2cHid::new(Client::new(addr), Config::new(desc_reg))`.
3. `identify(&mut bus, hal)` → `HidDesc` (quirks resolved from its ids).
4. `parse(&mut bus, hal, attn, &mut rdesc)` → the report descriptor;
   `hid::ReportSizes::scan` sizes it, `wire::input::buffer_size` the input
   buffer.
5. `start(&mut bus, hal)`.
6. On each interrupt: `read_input(&mut bus, hal, &mut buf)` and
   `Input::report(&buf)`; or, if your interrupt path reads the bus itself,
   read `input_read_len(buf.len())` bytes and call `on_input` (sync).
7. `get_report`/`set_report`/`output_report` for feature and output
   reports; `suspend`/`resume`/`shutdown` around power transitions.

## Known gaps

* No HID report parsing beyond sizes, no usage mapping, no input-event
  layer (`hid-core.c`, `hid-input.c`, `hid-multitouch.c`): reports are
  handed to the caller raw.
* The DMI tables of `i2c-hid-dmi-quirks.c` (descriptor and report
  descriptor overrides for firmware without them) are not carried; a
  caller with one uses `use_descriptor` and skips `parse`'s read.
* No panel-follower sequencing (`drm_panel_follower`), no wakeup-IRQ
  handling, no `HID_QUIRK_*` (hid-core quirks) beyond the I2C-HID table.
* Model-only: no QEMU device exists; the model is written from the spec,
  not captured from hardware.
* The HID class pieces (report types, class requests, the report
  descriptor tokenizer and sizes, boot reports) are `pure-hid`'s, shared
  with `pure-usb`'s boot HID driver.
