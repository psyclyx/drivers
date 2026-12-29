# UWB Controller Interface

`halos-uci` is a no_std, allocation-free codec. It follows the
[AOSP wire definitions](https://android.googlesource.com/platform/external/uwb/+/ac502199f0ae0960baed4e43363bdfcee7e49c9b/src/rust/uwb_uci_packets/uci_packets.pdl)
and [variable DL-TDoA layout](https://android.googlesource.com/platform/external/uwb/+/ac502199f0ae0960baed4e43363bdfcee7e49c9b/src/rust/uwb_uci_packets/src/lib.rs).
It uses four-byte HAL headers on the wire. Linux `qm35s/hsspi_uci.c`
also treats vendor message types 4 through 7 as wide-length packets.

- `Frame` parses one packet. `Frames` validates packed packets before
  yielding the first one. `Message::fragments` and `Assembler` handle
  boundary flags, mismatched IDs and caller-supplied storage limits.
- `Command` encodes device capabilities and settings, session management,
  application parameters, multicast peers, ranging controls and Android
  power and country requests. `Response::parse` correlates the request.
  `Response::success` decodes typed results. `settings` also exposes
  per-parameter failures. Keep the v1 session ID until a v2 controller
  supplies a session handle. `session::Schedule` encodes tag round
  selections, hybrid controller and controlee phases, and per-peer
  data slot allocations. `session::Multicast` needs an explicit version
  since either status layout can have the same lengths and count bytes.
  The v2 `members` encoder takes private sub-session material by reference.
  Never log packet buffers. The host clears them on completion and abort.
- `Notice` covers state, errors, ranging results, credits and transfer
  status. `ranging::Report` handles short and extended addresses,
  two-way, one-way AoA and DL-TDoA records including variable timestamp
  widths, optional location and active rounds. `diagnostic::Report`
  validates complete Android frame reports before lending RSSI, angles,
  channel impulse responses and segment metrics with first and peak
  paths. Packed samples remain in controller order and wire units.
- `data::Data` encodes and inspects application sends and decodes receipts.
  `DeviceInfo::version` selects the maximum packet size capability in
  `Version::data_limit`. Use `session::Flow` once per token, apply events
  in order and reserve a credit for **each** fragment. This follows the
  [UCI manager](https://android.googlesource.com/platform/external/uwb/+/ac502199f0ae0960baed4e43363bdfcee7e49c9b/src/rust/uwb_core/src/uci/uci_manager.rs).
  Deinitialization retires a token. Discard the flow on reset. Session
  policy, radio limits, storage, dispatch and recovery belong to the host.
- Use `Message` directly for extensions, including controller-specific
  commands. Untyped vendor events and trailing ranging data are retained.

## Verification

22 native tests include four properties and every truncation of multiple
fixed and variable measurement records. Thirteen Kani harnesses cover packet
identity and size, reassembly, session-init encoding, counted TLVs,
versioned capabilities, active-state credit consumption, allocation
width, multicast counts and nested measurement sizes. The QM35
controller and model exercise the codecs over SPI.

No controller, RF configuration, credentials or country database live
in this crate. RF manufacturing commands, radar and proprietary
diagnostics are available through the raw wire layer only.
