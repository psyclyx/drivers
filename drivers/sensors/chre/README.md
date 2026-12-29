# halos-chre

## Protocol

Android Context Hub Runtime host client over `ipc::Packet`. The codec
covers all 47 members of the AOSP
[host message union](https://android.googlesource.com/platform/system/chre/+/77beed6007208e42009a789eab55df13f9069e0b/platform/shared/idl/host_messages.fbs).
It uses the same little-endian FlatBuffers layout and required inline
HostAddress as the
[host side](https://android.googlesource.com/platform/system/chre/+/77beed6007208e42009a789eab55df13f9069e0b/host/common/host_protocol_host.cc)
and [hub side](https://android.googlesource.com/platform/system/chre/+/77beed6007208e42009a789eab55df13f9069e0b/platform/shared/host_protocol_chre.cc).
It also supports application inventory, settings, diagnostic dumps and
packed logs, low-power microphone and NAN notifications, LE credit-based
socket offload, message hub discovery and endpoint sessions.

## Wiring

1. Supply a packet endpoint carrying one complete MessageContainer per
   packet. This can be a numbered AoC service using
   [aoc-channel](../../platform/aoc-channel/README.md), where supported
   by the running firmware. For separate RX and TX queues, construct
   `google_aoc::Controller::pair` in host order. The [Google service
   list](https://android.googlesource.com/device/google/gs-common/%2B/755a64eca6e84e1dbcf9bc5b79d4e5e20ec6d331/aoc/sepolicy/file_contexts)
   includes both numbered channels and `chre_data_rx`, `chre_data_tx`
   and `chre_ctl`. Confirm framing and any control requirements with
   the firmware before binding. Set `Config.client` to the assigned
   host ID. The host handles demultiplexing across logical channels.
2. Provide one retained request buffer, one receive buffer large enough
   for incoming packets and outgoing notifications, and a receipt cache.
   Call `Controller::start` after connecting. Use `Message::QueryHub` and
   `Message::ListApps` to obtain runtime limits and app IDs. Enumeration
   includes system apps. Variable-length tables decode lazily through
   `Sequence`. Borrowed fields expire at the next mutable access.
3. Send notifications with `try_notify` or `notify`. Submit a command
   with `begin`, pump `advance` and collect a correlated response with
   `complete`. The async `execute` combines those steps. One request may
   be outstanding. Check returned success and delivery code fields.
   No host daemon, policy engine or application ID list is built in.
4. Pump incoming traffic on interrupts and when `needs_ack` is set.
   The callback returns a delivery code for reliable incoming data.
   Enforce endpoint ownership and permission grants in this callback.
   The client checks that a nanoapp's requested permissions fit its
   declaration before delivery. The host still owns attribution, user
   consent, policy changes and routing of broadcasts and foreign IDs.
5. For hub-to-hub traffic use `session::Session` to retain IDs across
   opening, acceptance, data transfer and closure. Capture `binding()`
   before polling. Pass the same token to `Session::offered` for incoming
   requests and `observe` for matching asynchronous close notifications.
   Use `message(&controller, …)` only on the live connection. Keep tokens
   and sessions with the controller instance that issued them.
   Complete or reject all endpoint work before closing the port.
   Cancel an unpublished open with `Session::cancel_unsent` so both the
   connection and the session return to their initial state.
6. When time sync is requested, report `Message::Time` with the signed
   [host minus hub offset in nanoseconds](https://android.googlesource.com/platform/system/chre/+/77beed6007208e42009a789eab55df13f9069e0b/host/hal_generic/common/chre_connection.h).
   For AoC, release the port, use `Controller::correlate` on the AoC
   driver and call `Stamp::host_offset(hz)` on its sample if the runtime
   timer uses the AoC tick origin. Reopen the connection to notify.

## Retry and recovery

The defaults follow the
[host communication manager](https://android.googlesource.com/platform/system/chre/+/77beed6007208e42009a789eab55df13f9069e0b/core/include/chre/core/host_comms_manager.h)
and the [multi-client host](https://android.googlesource.com/platform/system/chre/+/77beed6007208e42009a789eab55df13f9069e0b/host/hal_generic/common/multi_client_context_hub_base.cc).
Reliable sends retain the original encoded bytes. The default maximum
is four publications at 250 ms intervals within one second. A missing
status or transient result is eligible for retry. Provide enough receipt
entries for all incoming reliable messages during the default three
second retention window. A full cache yields a transient response
without delivering the message. A duplicate returns the earlier terminal
result without calling the application again.

Cancel an unpublished request with `cancel_unsent`. Timeouts and dropped
futures preserve transaction state. Call `finish` to collect a late reply.
After an expired reliable send, `abandon_delivery` permits new traffic.
Keep sequence and transaction IDs distinct while late replies can exist.
Identity-free responses require serialization until collected or a
confirmed reset. Call `lost` on service withdrawal. Transport errors
and reported boot changes invalidate the binding and discard payloads and
receipts automatically before old acknowledgements reach a new hub.
Inspect the pending key before `after_reset`, which requires a confirmed
peer reset and removal of stale queued traffic. Reopen endpoint sessions
on the new connection even if the firmware recycles an endpoint ID.

## Applications and diagnostics

- Parse the standard [40-byte header](https://android.googlesource.com/platform/system/chre/+/77beed6007208e42009a789eab55df13f9069e0b/build/build_template.mk)
  with `image::Header`, or split a contiguous image with `Image::parse`.
  Supply authorized image bytes externally. The platform performs image
  authentication, hardware checks and policy enforcement.
- Set fragment size from `Loader::capacity` for the packet MTU. The
  [fragmented load protocol](https://android.googlesource.com/platform/system/chre/+/77beed6007208e42009a789eab55df13f9069e0b/host/common/fragmented_load_transaction.cc)
  numbers fragments starting at one. The first carries full metadata.
  `Controller::load` can resume with the same loader and encoded bytes
  on the same connection. Create a fresh loader after a restart.
  An early acknowledgement confirms placement before linking and startup.
  Firmware-side file loading is a separate request with an empty binary.
- Use `logs::Records` to iterate unaligned legacy or V2 buffers. Token
  dictionaries, Bluetooth snoop interpretation and display of strings belong to the integration.

## Verification

| Scope | Tier | Evidence |
| --- | --- | --- |
| Wire format | T1 | All 47 variants round-tripped. Each synthetic Rust packet was accepted by the AOSP [generated C++ verifier](https://android.googlesource.com/platform/system/chre/+/77beed6007208e42009a789eab55df13f9069e0b/host/common/include/chre_host/generated/host_messages_generated.h). A C++ nanoapp message is also decoded in Rust. |
| Host behavior | T2 | Stateful hub peer with fragmentation, failure injection, dropped acknowledgements, endpoint sessions, dump accounting, callback order, permission checks and duplicate cache pressure |
| Integration | T2 | Numbered channel on simulated AoC with DMA sync and fence audits plus surprise removal across 18 MMIO accesses, plus 34 during interrupted load, watchdog reset and reload. Split RX and TX queues with time sync and removal at all eight mailbox accesses |
| Invariants | T3 | Eight Kani harnesses for tags, correlation, delivery, permissions, image headers, loading duplicate retention and stale session rejection |

34 tests passed natively and under Miri with four property cases. The WASI example enumerates a synthetic hub and
recovers from a dropped delivery status. Debug x86-64 future sizes in
bytes are 400 for execute, 256 for finish, 432 for load, 448 for notify
and 328 for session completion. Criterion targets compile packet and
log operations without recording performance claims.

## Known gaps

Hardware and firmware-specific routing remain unverified. An integration
whose service splits or wraps complete CHRE packets must provide the
corresponding transport adaptation. Firmware-specific control handshakes
and Bluetooth offload framing are outside the AOSP wire format. AOSP schema fields carrying C strings
require a terminating NUL. Endpoint-specific service payloads remain
opaque. No application, vendor firmware or calibration data is bundled.
