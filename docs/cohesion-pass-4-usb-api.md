# usb public API: landed (F3a, step 1)

Everything below compiles across usb, usb-model, xhci (feature `usb`), usb-uas,
usb-ncm, usb-audio, btusb (lib), and scenarios (aarch64, features
nvme,xhci,usb,usb-classes); `cargo nextest run -p pure-usb -p pure-xhci -p pure-usb-model
-p pure-usb-uas -p pure-usb-ncm -p pure-usb-audio --features pure-xhci/usb`: 363/363 pass.
The class crates got only the minimal mechanical edits listed at the end. From now on
F3a changes usb's public API additively only and appends here.

## Crate layout and features

* `usb::xhci::{XhciHost, SlotMemory}` -> `xhci::hcd::{XhciHost, SlotMemory, HostParts}`
  in pure-xhci behind feature **`usb`** (pure-xhci gains an optional dep on pure-usb,
  `default-features = false`). pure-usb has no `xhci` feature and no xhci dependency.
  The old `usb/tests/xhci.rs` is `drivers/usb/xhci/tests/hcd.rs` (required-features `usb`).
* pure-usb features: `default = ["storage", "hid"]`.
  * `storage`: `class::storage` (`BulkOnly`, `CommandStatus`, `Data`, `StorageFlags`) and the
    `scsi` dependency (now optional).
  * `hid`: `class::hid` (`BootInterface`, `BootKind`, `Keyboard`, `resubmit_after`).
  * `wire::*` (incl. `wire::bot`, `wire::hid`) stays unconditional.
  * usb-uas: `usb = { .., default-features = false, features = ["storage"] }` (it uses BulkOnly
    for the BOT fallback). btusb: `default-features = false`. ncm/audio already were.
* scenarios: `usb` dep `features = ["storage", "hid"]`; scenario feature `usb` enables `xhci/usb`.

## Errors (`usb::error`, D7.1)

`usb::Error` is now `hw::Error<usb::error::Vocab>` (`hw::errors!`). Old -> new:

| old | new |
|-----|-----|
| `Error::Timeout { waiting_for, timeout }` | unchanged |
| `Error::ControllerGone` | `Error::Gone` |
| `Error::Disconnected` | `Error::Device(Fault::Disconnected)`; const `usb::error::DISCONNECTED` for constructing/comparing (not usable in patterns) |
| `Error::Transfer { error, during }` | `Error::Device(Fault::Transfer { error, during })` |
| `Error::Protocol(p)` | `Error::Device(Fault::Protocol(p))`; `Error::from(p)` / `p.into()` constructs |
| `Error::EnumerationFailed` / `PortNotEnabled` / `DebounceFailed` | `Error::Device(Fault::…)` |
| `Error::BadHub(b)` | `Error::Device(Fault::BadHub(b))`; `Error::from(b)` |
| `Error::Invalid(i)`, `Error::Unsupported(u)` | unchanged (enums now have Display) |
| `Error::transfer(what, e)` | `e.during(what)` (method on `TransferError`) |
| `Error::timed_out(what, t)` / `Error::from_wait` | gone: `Error::Timeout { waiting_for, timeout }` / `?` on `hw::wait` results |
| `e.is_gone()` / `is_stall()` / `is_timeout()` | same names on trait **`usb::ErrorExt`** (import it); plus `transfer_error() -> Option<TransferError>`. Not `const`. |

New `Wait` labels: `DisableDevice`, `ResetDevice`, `Cancel` (for `hw::ignore`). Re-exported
at the root: `Error, ErrorExt, Fault, Invalid, Unsupported, Protocol, BadHub, Wait, Result`.
`Protocol` and `BadHub` implement Display.

## TransferError (the URB status vocabulary)

Kept as a typed enum with the same variants (`Stall, TransactionError, Babble, Timeout(Timeout),
Cancelled, Disconnected, ControllerGone, Busy, Host(u8), Unsupported`). Added: `Display`,
`const fn halts(&self) -> bool` (Stall | TransactionError | Babble), `const fn during(self, Wait) -> Error`.

## HostController (`usb::host`)

* Bounds (D5.1): every async method takes `H: Sleep + Barrier + Diag` (was `H: Hal`); `submit`,
  `submit_stream`, `submit_isoch` and `poll` take `B: Barrier`. Callers with `H: Hal` are
  unaffected; **implementors** must change their signatures (done for ModelHost, XhciHost,
  uas `NoStreams`/`Rec`/bench `NopHost`, audio bench `NullHost`).
* `impl<HC: HostController + ?Sized> HostController for &mut HC` — a class driver can hold
  `&mut host` (forwards every method, defaults included).
* `fn poll<B: Barrier>(&mut self, hal: &B) -> Polled` (was `-> bool`):
  `enum Polled { Idle, Progress, Backpressure }`, `Polled::any(self) -> bool`.
* New `fn cancel_transfer<H>(&mut self, hal, dev, endpoint, token: u32, timeout) -> impl Future<Output = Result<bool, TransferError>>`
  (Linux `usb_unlink_urb` on one URB). `Ok(true)`: was in flight, gone, never reported.
  `Ok(false)`: not in flight (already completed; its completion is queued or taken). Other
  transfers on the endpoint keep running in order. Default: `Err(Unsupported)`. Implemented by
  `XhciHost` (Stop Endpoint, No-Op or Set TR Dequeue for that TD, re-ring the rest unless halted;
  streams too) and `ModelHost`.
* `Transfer` gained `pub flags: TransferFlags`. Construct with `Transfer::new(endpoint, data, token)`
  and `.with_flags(TransferFlags::ZERO_PACKET)`; `Transfer::needs_zero_packet(max_packet)`.
  `TransferFlags` is a `hw::flags!` set bit-compatible with `urb->transfer_flags`:
  `ZERO_PACKET = bit 6, "URB_ZERO_PACKET"` — on a bulk/interrupt OUT whose length is a non-zero
  multiple of wMaxPacketSize, the host sends a trailing zero-length packet (xHCI: a second
  one-TRB TD, Linux `need_zero_pkt`); the transfer completes once with the data length.
  ModelHost delivers the ZLP to the function as an empty OUT packet and counts it
  (`UsbModel::zero_packets`).
* `transfer_msg` (usb_bulk_msg) now uses `hw::wait::until` (label `Wait::Transfer`) and
  `hw::ignore` for the cancel after a timeout; bounds `H: Sleep + Barrier + Diag`.

### The Backpressure contract (lossless inbox)

A host never drops a completion. When its completion queue is full it stops reading the
controller's events (they stay on the xHCI event ring) and `poll` returns
`Polled::Backpressure`; the caller takes completions (`take_completion`/`take_any_completion`)
and polls again. Command completions (xHCI 8-entry mailbox) follow the same rule. Port changes
are a bit set and never block. `XhciHost` has a 5th const generic `Q = COMPLETION_QUEUE (64)`
for the queue size; `dropped_completions()` is gone. ModelHost has
`ModelConfig::completion_queue` (default 64). A waiter on one endpoint (`transfer_msg`,
`XhciHost::control`) only takes its own endpoint's completions, so if *other* endpoints'
completions fill the queue, that wait cannot progress until their owner drains: drain every
endpoint you have transfers on.

### The halt-on-error rule (documented on the trait, "Halted endpoints")

* A bulk/interrupt transfer completing with Stall, TransactionError or Babble
  (`TransferError::halts()`) leaves its endpoint **halted on the host**: transfers queued
  behind it stay queued but do not run, `submit` on it returns `Err(Stall)` until cleared.
* The **owner of the endpoint** (the class driver) clears it: after `Stall`,
  `usb::enumerate::clear_halt` (CLEAR_FEATURE(ENDPOINT_HALT) + `host.reset_endpoint`); after
  `TransactionError`/`Babble` the device has not halted, so `host.reset_endpoint` alone. The
  queued transfers then resume (cancel them first if you want them gone).
* EP0: the HCD recovers it before `control` returns the error; never left halted.
* Isochronous endpoints never halt (an error is that packet's status).
* `reset_endpoint` on an endpoint that is not halted does nothing.
XhciHost and ModelHost both follow it (ModelHost halts on any non-isoch error, as before).

## Configuration (`usb::config`)

* `Configuration<const I = 8, const E = 16, const R = RAW_DEFAULT (512)>` keeps the first `R`
  raw bytes of the configuration blob: `fn raw(&self) -> &[u8]` (what `extra` ranges index),
  `fn raw_complete(&self) -> bool` (false when wTotalLength > R: pick a larger `R` and
  `Configuration::<I, E, R>::parse` yourself). `enumerate::configure` returns the default `R`.
  Use `config.raw()` instead of keeping the scratch buffer alive for class descriptors.
* `pub fn common_endpoints<'a>(eps: impl IntoIterator<Item = &'a EndpointDescriptor>) -> CommonEndpoints`
  (Linux `usb_find_common_endpoints` over any endpoint list); `Configuration::common_endpoints(ifnum, alt)`
  now calls it. `CommonEndpoints::bulk_pair() -> Option<(EndpointDescriptor, EndpointDescriptor)>`.
  Both re-exported at the root (`usb::common_endpoints`, `usb::CommonEndpoints`).

## Descriptor walks: `usb::DescriptorHeaders` (`usb::wire::ch9`)

```rust
pub struct DescriptorHeader { pub offset: usize, pub len: u8, pub kind: u8 }
impl DescriptorHeader {
    pub const fn range(&self) -> Range<usize>;                  // offset..offset+len
    pub fn byte<B: ByteSource + ?Sized>(&self, src: &B, i: usize) -> u8;   // 0 past the end
    pub fn subtype<B: ByteSource + ?Sized>(&self, src: &B) -> u8;          // byte 2 (CS_* subtype)
}
impl<'a, B: ByteSource + ?Sized> DescriptorHeaders<'a, B> {
    pub fn new(src: &'a B, start: usize, end: usize) -> Self;   // end clamped to src.len()
    pub fn in_range(src: &'a B, range: Range<usize>) -> Self;
    pub const fn skipping_zero_bytes(self, min_len: u8) -> Self; // cdc_parse_cdc_header rules
    pub fn find_kind(&mut self, kind: u8) -> Option<DescriptorHeader>; // snd_usb_find_desc
    pub const fn position(&self) -> usize;
    pub const fn garbage(&self) -> u16;        // zero bytes skipped (CDC mode)
    pub const fn stopped_early(&self) -> bool; // stopped at a malformed descriptor
}
impl Iterator for DescriptorHeaders<'_, B> { type Item = DescriptorHeader; }
```

Default rules (usb_parse_configuration's pre-scan / `__usb_get_extra_descriptor` /
`snd_usb_find_desc`): yield each descriptor with bLength >= 2 that fits the range; stop at the
first that does not. CDC mode: a zero byte is garbage (skipped one at a time, counted); a
descriptor shorter than `min_len` (CDC: 3) or past the range stops the walk. Every input
terminates. Proptests: agrees with `DescriptorIter`; CDC mode matches a transcription of
`cdc_parse_cdc_header`'s loop on arbitrary blobs and ranges. Kani: `descriptor_headers_in_range`.
(The type existed before yielding `(offset, type, len)` tuples; nobody outside usb used it.)

Survey, for F3c/F3b to adopt:
* uas `wire::desc::first_pipe_id` -> `DescriptorHeaders::in_range(config.raw(), ep.extra.clone()).find_kind(DT_PIPE_USAGE)` then `h.byte(src, 2)` (note: uas required >= 3 bytes left; a 2-byte descriptor of the right type would now be found with `byte(..,2) == 0`, check `h.len >= 4`).
* audio `wire::find_desc` / `find_csint_desc` -> `find_kind` + `subtype` (same rules exactly); `function::raw_endpoint` -> the default walk, stop at `kind == INTERFACE`.
* ncm `wire::cdc::parse_cdc_header` -> `.skipping_zero_bytes(3)`, `garbage()` and `stopped_early()` replace `h.garbage` / `h.truncated`.
* btusb `bind::layout` already uses `Configuration::common_endpoints`; uas `detect` may use `usb::common_endpoints`.

## Hub / Config

* `Hub::irq(&mut self, cfg: &Config, result) -> HubIrq` (was `-> Option<u64>` with the
  `Some(0)` sentinel): `enum HubIrq { Changed(u64), Resubmit, Reset, Stop }` (Linux `hub_irq`:
  `Stop` = cancelled/gone, do not resubmit; `Reset` = `hub->error` set after
  `cfg.retries.hub_irq_errors` failures in a row).
* `Retries` gained `hub_irq_errors: u8` (`LINUX`: 10). Construct with `..Retries::LINUX`.
* `Timeouts.debounce: Duration` + `debounce_step: Duration` -> `debounce: Bound`
  (`Bound::new(ms(2000), ms(25))`); `debounce_stable` unchanged. No other usb Timeouts field changed
  (`ctrl_get`, `ctrl_set`, `storage_reset_settle`, … keep their names and `Duration` type).
* `impl Default for Timeouts` / `for Config` removed: use `Timeouts::LINUX` / `Config::LINUX`.
* `log!` lines from usb no longer carry a `usb:` (or `usb-storage:`/`usb-hid:`) prefix.

## XhciHost (pure-xhci, feature `usb`)

* `xhci::hcd::XhciHost<M, D, SLOTS, EPS, Q = 64>`; `into_parts(self) -> HostParts<M, D, SLOTS, EPS>`
  (struct: `ctrl, commands, intr, dcbaa, memory: [SlotMemory<D, EPS>; SLOTS]`) — slot memory is
  returned now, not dropped. `dropped_completions()` removed (nothing drops).
* pure-xhci's own API changed too (only scenarios xhci.rs/usb*.rs and xhci tests use it): errors!
  (`Error::Gone`, `Device(Fault::Command(code))`, `Invalid(RingFull|NotHalted|Halted)` …),
  `Timeouts` fields are `Bound`s (no `reg_poll`, `*_poll`), `BulkRequest.zero_packet`,
  `Interrupter::{peek_event, consume, drain_while}`, `into_buffer(s)` on rings/contexts.

## Minimal mechanical edits made in class crates (for F3b/F3c to review, not redo)

* `Transfer { .. }` literals: `flags: usb::TransferFlags::NONE` added (uas uas.rs, ncm ncm.rs ×3,
  audio stream.rs ×3, btusb transport.rs ×2).
* `usb::Error::ControllerGone` -> `usb::Error::Gone`, `usb::Error::Disconnected` ->
  `usb::Error::Device(usb::Fault::Disconnected)`, `usb::Error::Transfer {..}` ->
  `usb::Error::Device(usb::Fault::Transfer {..})` in ncm/audio/uas error.rs, audio ctrl.rs,
  btusb lib.rs; `e.is_gone()` on a `usb::Error` -> `usb::ErrorExt::is_gone(&e)` (ncm ncm.rs ×2);
  uas `Error::is_gone` (const fn) matches the two variants directly.
* HostController impls (uas tests/common `NoStreams`, uas.rs test `Rec`, uas bench `NopHost`,
  audio bench `NullHost`): method bounds and `poll -> usb::Polled`.
* audio tests/common `poll()` returns `self.host.poll(&sim).any()`; uas tests/common
  `usb::Error::Disconnected` -> `usb::error::DISCONNECTED`; unused `Hal` imports removed (uas).
* Cargo: uas `usb` dep `features = ["storage"]`; btusb `usb` dep `default-features = false`.
* READMEs: `usb::xhci::XhciHost` -> `xhci::hcd::XhciHost` (uas, audio, btusb one line each).
* scenarios usb_classes.rs: `use xhci::hcd::{SlotMemory, XhciHost}`; `into_parts()` -> `HostParts`
  fields.

Not done (btusb tests): `drivers/bluetooth/btusb/tests/usb.rs` fails on `Harness::transport_mut`,
an F3b/bt-hci change in flight, unrelated to usb.

## What the class drivers should adopt (F3c/F3b)

* `Transfer::new(..)` instead of literals; `TransferFlags::ZERO_PACKET` instead of ncm's separate
  zero-length transfer (ncm README gap).
* `host.cancel_transfer(..)` for uas per-URB unlink (uas README gap) instead of cancel-and-requeue.
* Handle `Polled::Backpressure` in poll loops (take completions, poll again).
* `config.raw()` + `DescriptorHeaders` instead of a kept scratch blob and the private walks above.
* The halt rule: clear with `enumerate::clear_halt` after Stall, `reset_endpoint` after
  TransactionError/Babble.
* Borrow the host (`&mut host` is a `HostController`) where a class value owned it only to call it.
* Narrow your own bounds: data paths `B: Barrier`, control `H: Sleep + Barrier + Diag`.

## Appended by F3a (step 2): xhci API changes that touch usb_classes.rs

* `xhci::Config::for_pci_config(&cfg, hci)` is gone (D7.4). Write
  `xhci::Config::for_pci(hw::PciKey::read_from(&FunctionConfig::new(&ctx.cfg, func.bdf)), hci_version)`
  — it returns `Option<Config>` (always `Some`; use `.ok_or_else(|| err("xhci config"))?`).
  This is the only change usb_classes.rs needs (line ~99); F3a has not edited it.
* `xhci::Config` gained `retries: xhci::Retries` (use `..Config::new(quirks)`), `Default` is gone.
* `xhci::IrqStatus` -> `xhci::Irq`; `Controller::irq_status()` no longer acknowledges; use
  `ctrl.irq_handle(bar, msi).take_irq()` and `XhciHost::on_irq(hal, irq) -> Polled`.
* `xhci::pci_quirks(id, rev, hci)` -> `xhci::quirks_for(PciKey, hci)`; version-derived
  SPURIOUS_SUCCESS is in `Controller::detected()` (still included in `Controller::quirks()`).

Additive usb items since the marker: `usb::port::{PortMachine, Action, Debounce, DebounceStep}`
(re-exported at the root), `usb::error::Wait::{DisableDevice, ResetDevice, Cancel}`.
* `usb::Timeouts` gained `storage_go_slow: Duration` (125 µs, `US_FL_GO_SLOW`); `enumerate::DeviceState` implements `hw::Staged` and its changes go through `hw::lifecycle::enter`.
