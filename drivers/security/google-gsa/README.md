# halos-google-gsa

## Scope and Linux files

Google security processor mailbox and trusted hardware-manager connections.
[Google GSA sources](https://github.com/LineageOS/android_kernel_google_gs-6.1_google-modules/tree/25a95e4a29816368c4877c42d7c6865a75236164/soc/gs/drivers/soc/google/gsa)
supply the request and reply format, wake protocol, image loader and
GSC TPM datagram and NOS application paths. The controller uses
`gs-mailbox` with receive bank zero. The `manager` module uses the shared
`gsa` hardware-manager protocol over a caller-bound `ipc::Packet`.
Waits are bounded.

## Integration

Attach with a dedicated coherent DMA page. Start, acquire the wake
reference, then activate the platform DMA domain. `load` supplies
the authentication metadata address and the physical address of the
staged firmware. Authentication is performed by GSA. Command completion
requires the matching response bit, tag, word count and firmware status.
Keep mappings and wake resources alive through a late response. Use
`recover` for that response, or `after_reset` only after an actual
external reset. Disable the DMA domain before releasing the reference.

## Debug telemetry

After start, `sjtag_status` uses a three-word reply from
[the GSA mailbox](https://github.com/LineageOS/android_kernel_google_gs-6.1_google-modules/blob/25a95e4a29816368c4877c42d7c6865a75236164/soc/gs/drivers/soc/google/gsa/gsa_core.c#L472).
It samples consent, hardware status and timer together, without acquiring
a DMA wake reference or caching a previous observation. A command error
reports the original status word. Use `recover` to drain a cancelled query.

## Hardware managers

Bind a fresh authenticated Trusty endpoint to `Image::Dsp.port()`,
`Image::Tpu.port()` or `Image::Aoc.port()`. Construct
`manager::Channel::new(packet, image, manager::LINUX)`. The standard
per-direction bound is ten seconds. Query `Command::Get` to reconcile
ownership. DSP firmware sets report `Status::Loading` until all required
images are loaded. With `Status::Loaded`, request `Command::Start` and
require `Status::Running` before using the processor. DSP and TPU support
suspend and resume. AoC supports release-reset and reset. Use shutdown
and then `unload` to relinquish ownership, including partial DSP sets.

The channel has no transaction number. Use `finish` after timeout or a
cancelled operation. Only `Phase::Queued` permits `cancel_unsent`.
After a protocol or transport fault retrieve the endpoint with
`into_port`, disconnect and rebind before querying current ownership.
The mailbox implements `gsa::Loader`, including image-specific recovery.
The service implements `gsa::Manager`. The embedding serializes clients
and keeps firmware memory inaccessible to other users until unload.

## Storage key distribution

[`gsa::kdn::Service`](../../../subsys/gsa/src/kdn.rs) implements the
published `gsa_mbox.h` commands 72–75. Firmware retains the storage
keys. The interface passes only opaque ESK-wrapped values, an optional
software child and slot indices. `Operation::Configure` selects software
per-file derivation and PRDT IVs. Apply the host reset required by the
[Exynos UFS engine](../../storage/ufs/README.md). Use `Operation::Restore`
after a host reset while the security processor still holds the keys.

Hold the wake reference and DMA domain through install, eviction and
derivation. The occupied DMA span must fit in GSA's 36-bit address
space. The ABI uses five request words in the order defined by
`gsa_core.c`, one response word and a shared in-place buffer. An empty
install evicts the slot. A derivation publishes exactly 32 bytes.
Serialize storage users and drain the host before changing a slot.

A dropped command retains the staging area. Call `finish_kdn` or
`recover` before reuse. A late software result is discarded. The
controller clears staged bytes after a valid reply, including a matching
firmware rejection, or after `after_reset` on an externally quiesced
engine. Malformed replies require reset. The caller must protect and
erase inputs and outputs. Use synthetic values in traces.

## Verification and gaps

T1 lengths and address words. T2 modeled DMA including high physical
addresses, rejected authentication, stale and oversized replies,
datagrams, late wake completion, reset recovery, 424-access audit and
removal sweep. T3 proofs for address splitting and returned lengths.
Twenty-five tests include six for KDN and nine for the manager and its interaction with
the mailbox, covering simultaneous DSP and TPU state, partial image
sets, invalid replies, service rebind, reset, late delivery and removal.
Debug x86-64 Send futures measure 352 bytes for acquire or status, 368 for load,
416 for datagram, 424 for call, 408 for KDN and 384 for late KDN completion. Manager command, unload and finish
measure 384, 384 and 312 bytes. Criterion builds request and reply
parsing. `google_gsa_wasm_demo` exercises GSC transfers, KDN install, restore and eviction.
`google_gsa_manager_wasm_demo` loads three synthetic DSP images,
transitions through suspend and resume, and checks final release.

The model checks DMA and protocol behavior and performs no cryptography.
The platform provides firmware, its physical memory allocation, S2MPU
runtime power, secure service channels and the GSC external interrupt.
No physical testing.
