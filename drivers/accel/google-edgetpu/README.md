# Google Rio Edge TPU

## Scope

This driver stages a protected image, runs the local chip power sequence,
authenticates through GSA, installs both SSMT banks and exchanges control
and standard VII packets with the firmware. It manages isolated virtual
groups, external processor mailboxes, power limits, reverse requests,
telemetry and the software watchdog. All hardware and service bindings
belong to the embedding.

Linux references are the [Rio module](https://github.com/LineageOS/android_kernel_google_gs-6.1_google-modules/blob/25a95e4a29816368c4877c42d7c6865a75236164/edgetpu/rio/drivers/edgetpu)
and its GCIP headers, including `rio/config-{csrs,mailbox,pwr-state}.h`,
`edgetpu-{firmware,pm,device-group,mailbox,kci,ikv,telemetry}.c`,
`edgetpu-{vii-packet,sw-watchdog}.h` and `mobile-soc-gsx01.c`.
The register corrections in `src/quirks.rs` adapt
[Google's rio_patch_lpm](https://github.com/LineageOS/android_kernel_google_gs-6.1_google-modules/blob/25a95e4a29816368c4877c42d7c6865a75236164/edgetpu/rio/drivers/edgetpu/mobile-soc-gsx01.c#L653-L698),
Copyright (C) 2022–2023 Google LLC, GPL-2.0-only. Select `Silicon::Rio`
for affected revisions and `Silicon::Native` for corrected hardware.

## Layout and ownership

| Module | Responsibility |
| --- | --- |
| `wire` | Instruction remap, secure and shared data, telemetry prefix, PLL readback and external ring sizes |
| `memory` | Checked physical grants and arena positions, image staging and monitor buffers |
| `power` | Four power state machines, shareability, revision corrections and snapshots |
| `ctrl` and `lifecycle` | Secure ownership, domain attachments, resource votes, queue resets, shutdown and wake |
| `control` | Policy updates, usage reports, reverse firmware events, watchdog and telemetry |
| `client` and `peer` | PASIDs, virtual contexts, paired stream routes and three external mailbox reservations |
| `submit` and `irq` | Ticket ownership, shared VII completions, per-client credits, host fences and IRQ snapshots |
| `model` | Synthetic power block, GCIP mailboxes, SSMT, GSA and protocol checks |

Allocate a code window with the processor's instruction address and a
separate approved physical address. The signed image supplies its
firmware, shared and secure extents. A missing explicit data region
selects the one MiB code and one MiB shared defaults. Each configured
core uses a log and trace ring in sequence at the start of the shared
window. All control, user and external queues must occupy disjoint
ranges of the remaining pool. Hardware trace gets a separate read-write
grant. `Boot::grants` matches host-visible image entries in scratch then
fixed order. Grant scratch only to the firmware domain and replicate
the approved shared entries in each client domain. Read-only memory
and MMIO permissions remain distinct.

## Kernel integration

1. Bind the processor and mailbox windows from `Registers::from_top` or
   `Registers::split`, the shareability window and two full SSMTs.
   Specify the authorized PASID, virtual-context and elevated-client
   masks. Supply resource operations for the clocks, power and domain
   mappings. The caller owns interrupt routing, cache and memory policy,
   second-stage protection, wake locks and the GSA acquire reference.
2. Parse the caller's image with `gcip::image::Image` and provide an
   acquired `gsa::Loader` plus a manager session on the TPU service.
   Keep the same resources and channels available for cleanup if a
   request is interrupted. `start` verifies the layout before hardware
   access and completes the firmware exchange before accepting groups.
3. Open virtual groups with `Context`. Each group has eight command
   credits, further limited by the controller's fixed job table and
   mailbox capacity. Pin payloads and validate the private task format
   and nested pointers in the runtime. The driver checks each submitted
   descriptor against that client's payload grants. A successful VII
   reply may contain a nonzero runtime status.
4. Bind one MMIO-only IRQ handle for each line. Serialize `on_irq`,
   `service`, `poll`, `wait`, policy changes and group operations.
   Schedule `heartbeat` at `next_heartbeat`. Both active and idle periods
   are configurable. The firmware can update bus, memory and traffic
   votes with a single reverse command.
5. For host-fenced requests, supply single-shot inputs and host-produced
   outputs from the same `iif::Manager`. `Invalid::Waiting` consumes no
   credit. A fenced completion retains the ticket until `finish` signals
   its outputs. Deliver pending wakes to peer processors.
6. To connect GXP, use `connect`, map the returned queue pages into its
   approved client domain, then link the returned ID. Unlink, unmap the
   pages and `disconnect` in that order. Hardware owns the external
   queues while active. The integration test in `tests/offload.rs` uses
   both drivers on one simulation bus and one GSA mailbox.
7. Pause every healthy group before `suspend`. `wake` restores routing,
   firmware and successful policies. Resume selected groups explicitly.
   For normal teardown drain work, disconnect, close, synchronize IRQ
   handlers, then stop. On failure, `quiesce` first. Confirm peer halt
   before `peer_halted`. Resolve issued tickets via `finish`, `abort` or
   `discard` before `release`. After removal, the platform must reset
   inaccessible IPs and revoke mappings externally. Record the reset
   through `reset_after_removal` before releasing orphaned tickets.

## Cooling

Pass `Controller::throttle` as the async rate callback for
[GCIP cooling](../../thermal/gs-cooling/#accelerator-cooling).
It takes a kHz ceiling. Zero requests a thermal pause. Calling it before
startup or after shutdown stages the ceiling without powering the device.
The last accepted limit survives shutdown and is sent to new firmware
before accepting work. See the [integration tests](tests/cooling.rs).

[Linux](https://github.com/LineageOS/android_kernel_google_gs-6.1_google-modules/blob/25a95e4a29816368c4877c42d7c6865a75236164/edgetpu/rio/drivers/edgetpu/edgetpu-thermal.c#L31-L46)
blocks firmware bus-speed changes around the rate notification.
The driver preserves an explicit `Policy::BlockBus(true)` across this
operation. A temporary block must be released even after a rejected
rate. If release fails or a control future is cancelled, quiesce and
restart before retrying. A limit staged during suspend replaces the
previous limit on wake.

## Verification

[T1 properties](tests/memory.rs) cover telemetry partitions and queue sizing.
[T2 model tests](tests/) cover boot, context teardown and fault recovery.
[T3 Kani proofs](src/proofs.rs) cover mailbox layout and peer permissions.

| Check | Evidence |
| --- | --- |
| Native model | 52 tests including three generated properties |
| Miri | 51 tests with four cases per property, excluding the exhaustive removal sweep |
| Kani | Eight proofs for client authorization, remap geometry, peer grants, queue sizing, PLL fields and power state |
| DMA and fence audits | Normal boot, offload, submission, suspend and resume, plus a shutdown retry |
| Surprise removal | Every cut across 1,093 normal and 632 recovery MMIO operations including GSA |
| Control futures | Send, 1088 B start, 752 B open, 280 B wait, 800 B quiesce, 560 B release, 808 B suspend, 1016 B wake, 856 B stop, 888 B throttle in native debug tests |
| WASI | `google_edgetpu_wasm_demo` stages a synthetic image, runs one VII request and releases all resources |

Run `scripts/check.sh -p google-edgetpu` for the scoped gate. The
Criterion target measures external queue and telemetry planning.
No timings are claimed.

## Known gaps

Hardware and production firmware have not been exercised. The model
checks GSA protocol, sequencing, queue traffic and routing and returns
scripted firmware results. It does not execute inference, validate
signatures or emulate proprietary DSP-to-TPU messages. This driver
targets standard VII and protected 4 KiB image headers. LiteBuf,
firmware-driven TPU fence submission, direct userspace queue mappings,
post-quantum headers, sanitizer images, private crash-dump parsing and
secure client allocation remain outside this implementation.
