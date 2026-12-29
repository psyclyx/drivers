# halos-exynos-hdcp

Samsung DisplayPort content-protection client. Uses one Trusty packet
connection and a running native AUX adapter. The trusted application
owns authentication, randomness, revocation checks, credential storage,
session establishment and encryption. There are no private keys,
test-mode commands or software cryptography in this crate.

## Scope and Linux sources

| Area | Reference |
|---|---|
| Link notifications, demand, retry policy | `hdcp/samsung/auth-control.c`, `auth-state.c` |
| Service ABI and command layout | `hdcp/samsung/teeif.c`, `teeif.h` |
| Legacy exchange and repeater FIFO | `hdcp/samsung/auth13.c` |
| 2.2 AKE, locality, session and receiver lists | `hdcp/samsung/auth22.c`, `auth22-*.c` |
| Receiver fields and AUX offsets | `include/drm/display/drm_dp.h` |

Both versions require a successful service response for every
verification. The 2.2 path supports fresh exchanges, optional lookup
of pairings stored by secure firmware, locality retries with fresh
challenges, repeaters with up to 31 receiver identifiers and stream
management for one SST stream. Service level 5 is the Linux setting
for this wire protocol. The 1.3 path supports up to 127 public
selectors, in repeated reads of at most 15 bytes. Verification retries
retain the list after the destructive FIFO read. Both paths withhold the
session and the final encryption request until all required downstream
checks have succeeded. The driver confirms encryption by readback.

## Integration

1. Establish a private Trusty connection to `PORT` with room for
   1,032-byte requests and 1,036-byte replies. Bind `Controller::new`
   to this `ipc::Packet` and one caller-owned `Scratch`. Use a single
   client per service connection. The reusable `gsa::Exchange`
   serializes the packet headers and the caller's storage retains
   the 1,024-byte HCI union. Keep the scratch allocation private.
2. Keep protected pixels blank. Negotiate, train and configure the
   source, then call `connect`. The firmware controls the cipher on
   this path. Do not combine it with direct LINK cipher operations.
   `halos-exynos-dp` implements the `dp_aux::Aux` adapter.
3. Call `authenticate` on a firmware interrupt or a host content
   request. With `desired=false` the client honors trusted demand.
   `None` indicates no demand. Levels 2 through 5 require modern
   protection. Unknown levels fail closed. `Policy::Prefer22` may use
   legacy only when modern support is absent. A refusal, unsupported
   advertised version or link error never permits a downgrade.
   A service rejection is definitive except for the bounded rolling
   response and fresh locality checks. Enable protected scanout only
   for a current `session()` and a live, stable link.
4. Withhold protected pixels before processing a service interrupt,
   changed content demand or invalidated link. For CP_IRQ call `check`
   on the owner. A fresh receiver list requires new verification of the
   list and the stream response. `Action::Revoked` indicates verified
   withdrawal of encryption. If `retry` is true a separate call can
   authenticate again. A potentially changed sink requires a new
   connection.
5. On error or cancellation keep output blank and call `disconnect`.
   It drains an accepted request or discards an unsent one before
   disabling encryption, checking readback and notifying disconnection.
   An interrupted initial connection still reconciles any cipher
   inherited from an earlier owner. Retry interrupted teardown with
   the same channel. Preserve `attempts`
   through logical disconnect. Call `unplug` on physical removal.
6. A transport error or malformed packet poisons a service connection.
   Isolate display output and quiesce all old service operations.
   Obtain the old endpoint with `into_port`, close it, bind a fresh
   endpoint with `recover` and call `disconnect` to reconcile the
   cipher. Keep protection and display resources isolated if firmware
   cannot confirm shutdown.

## Verification

| Tier | Evidence |
|---|---|
| T0 | no_std, unsafe forbidden, clippy, rustdoc, wasm32 and bare metal |
| T1 | 4 framing tests including two properties and scalar byte order |
| T2 | 11 authentication and lifecycle tests, 15 negative and retry scenarios |
| T2 | 9 cancellation and recovery tests, including publication at all 21 service commands |
| T2 | Real Exynos LINK with CP_IRQ for both versions, removal at 14 legacy and 68 modern AUX commands |
| T2 | Real Trusty SMC, virtio rings and TIPC port, DMA and fence audits, removal at all 96 monitor accesses |
| T3 | Five Kani harnesses for demand, lengths, command identity, direction, status and SST shape |

44 tests including a Send check. Debug future sizes in bytes with
the service and sink models and `NopHal` are 608 for connect, 1216
for authenticate, 784 for check and 456 for disconnect. `Scratch`
occupies 1671 bytes. The Wasmtime example `exynos_hdcp_wasm_demo`
authenticates a simulated repeater and handles revocation. Criterion
builds without recorded timings.

## Limits

One trained SST source. MST, HDMI, direct content policy, secure
application installation and protected-buffer management are outside
this driver. The model checks stage order, fixed ABI layouts, synthetic
wire values and resource state. It has no cryptographic implementation
or real credentials. Hardware timing, interoperability and secure
firmware behavior require validation on an authorized platform.
