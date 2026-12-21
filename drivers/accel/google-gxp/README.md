# Google Callisto GXP

## Scope

This driver runs Callisto's three DSPs under their management processor.
It stages and authenticates one MCU and three core images, starts local
power state machines, routes both SSMT banks and brings up GCIP mailboxes.
The runtime can create isolated virtual devices, submit UCI work, pass
inter-IP fences, link a TPU client, collect logs and request power limits.

Linux references are the [Callisto module](https://github.com/LineageOS/android_kernel_google_gs-6.1_google-modules/blob/25a95e4a29816368c4877c42d7c6865a75236164/gxp/zuma)
and the shared GCIP headers there. The covered paths are
`gxp-firmware-loader.c`, `gxp-firmware.c`, `gxp-mcu-firmware.c`,
`gxp-firmware-data.c`, `gxp-vd.c`, `gxp-mcu-platform.c`,
`gxp-{kci,uci,iif}.c`, `gxp-gsx01-ssmt.c`, `gxp-lpm.c`,
`callisto-{pm,mcu,platform}.c` and `callisto/{csrs,lpm}.h`.
The slow-NoC register correction in `src/quirks.rs` contains adapted
data from [Google's patch_for_slow_noc_clk](https://github.com/LineageOS/android_kernel_google_gs-6.1_google-modules/blob/25a95e4a29816368c4877c42d7c6865a75236164/gxp/zuma/callisto-platform.c#L83-L119),
Copyright (C) 2022–2025 Google LLC, GPL-2.0-only. Select `Silicon::SlowNoc`
only for affected hardware.

## Layout and ownership

| Module | Responsibility |
| --- | --- |
| `wire` | DSP ELF32 loads, boot mode, local sequencer words and v2/v3 shared configuration |
| `memory` | MCU remap geometry, independent physical grants, authenticated staging and diagnostics |
| `power` | Shareability, manual and automatic PSM transitions, reset handshakes and boot monitor |
| `ctrl` and `lifecycle` | Secure ownership, domain attachment, power votes, control IPC, telemetry and teardown |
| `client` | PASIDs, per-device slices, both stream banks and offload linkage |
| `submit` and `irq` | Outstanding credits, UCI and fence references, queue and watchdog interrupt handling |
| `model` | Synthetic DSP block, GSA, register routes, simulated MCU queues and fence writes |

The MCU's 4 MiB instruction remap reserves the upper two MiB for data
including a 512 KiB shared area and a final boot page. Queue and telemetry
arenas must be disjoint suballocations of the data area. The controller
checks the CPU physical and DSP addresses of the shared and boot windows
against the same remap. Three independent core windows accept up to
1 MiB each. A validated ELF32 load writes only within its core's aperture.
The generic ELF reader in `mdt` supplies program headers. DSP flags and
placement follow GXP semantics.

Each live client gets a fresh generation, a zeroed 32 KiB slice,
read-only core mappings, protected and writable system pages, exact
scratch grants and its own payload pages. One of the sixteen slices is
reserved for the system descriptor. The two SSMTs use client-driven
mode. Context zero is reserved. Initial cache policy only affects
explicitly granted streams and fields, and teardown restores old values.
Set the compile-time client and job capacities to fit caller storage.
At most 16 UCI commands may be outstanding per virtual device.

## Integrating

1. Supply disjoint MMIO views in `Registers` and pinned DMA through
   `Buffers`. The caller owns physical address translation, the coherent
   fence tables, SMMU and second-level protection setup, a GSA wake
   reference and an IPC channel bound to the DSP hardware manager.
2. Build `Config::callisto` with the available PASID mask, silicon and
   supplementary command capacity. The power and domain provider uses
   `gcip_runtime::Provider`. Reserve every declared mapping independently
   before passing it as a grant. A signed image cannot add a grant.
3. Parse the files with `Images::parse`, supply optional properties and
   diagnostics in `Boot`, then call `start`. Authentication uses the
   `gsa::Loader` and `gsa::Manager` traits. The caller keeps grants, DMA
   and the same secure session live across cancellations and retries.
4. Use `open` to bind each client. For offload, pin the peer and both
   queues before `link`. Keep them pinned until `unlink` completes or
   both processors are confirmed quiescent. The runtime validates all
   private command formats and nested pointers.
5. Publish with `submit` or `submit_fenced`. Bind one `IrqHandle` per
   line and deliver snapshots to `on_irq`. Serialize `service`, `poll`
   and `wait` with other owner operations. A fenced reply still owns
   its references until `finish` observes all device signals. Retry
   `unblock` on mailbox pressure. Pass the same `iif::Manager` that
   provisioned the coherent tables in `Boot`.
6. Drain, unlink, close, synchronize interrupt handlers and stop. A
   timeout preserves unresolved ownership. After interrupted control
   operations call `quiesce`. Retire remaining tickets via `abort` or
   `discard` and call `release`. A failed recovery keeps power and
   mappings live for retry. A malformed manager transport needs a
   newly bound channel. Removal requires external reset and platform
   cleanup before memory reuse. `reset_after_removal` records the
   caller's reset confirmation for resolving orphaned jobs.

## Cooling

Pass `Controller::throttle` as the async rate callback for
[GCIP cooling](../../thermal/gs-cooling/#accelerator-cooling).
It takes a kHz ceiling. Zero requests a thermal pause. Calling it before
startup or after shutdown stages the ceiling without powering the device.
The last accepted limit survives shutdown and is sent to new firmware
before accepting work. See the [integration tests](tests/cooling.rs).

The MCU uses [the throttling notification](https://github.com/LineageOS/android_kernel_google_gs-6.1_google-modules/blob/25a95e4a29816368c4877c42d7c6865a75236164/gxp/zuma/gxp-thermal.c#L33-L62).
The separate `thermal` command sets the firmware thermal-control enable
flag. A rejected notification leaves the last accepted limit intact.

## Verification

[T1 properties](tests/memory.rs) cover ELF extents and slice isolation.
[T2 model tests](tests/) cover core startup and watchdog recovery.
[T3 Kani proofs](src/proofs.rs) cover boot addressability and slice separation.

| Check | Evidence |
| --- | --- |
| Native model | 53 tests including three generated properties |
| Miri | 52 tests with four cases per generated property, excluding the exhaustive removal sweep |
| DMA and fence audits | Clean normal boot, offload, work and teardown, plus a recovery boot |
| Surprise removal | Every cut across 588 normal and 665 recovery MMIO operations including GSA |
| Kani | Seven proofs for PSM encoding, boot region, ELF extent, shared layouts, logger and arena bounds |
| Control futures | Send, 960 B start, 728 B open, 280 B wait, 704 B quiesce, 624 B release, 760 B stop, 704 B throttle in native debug tests |
| WASI | `google_gxp_wasm_demo` boots four synthetic images, executes one UCI transaction and tears down |

Run `scripts/check.sh -p google-gxp` for the scoped gate. The Criterion
target covers command and descriptor preparation. No timings are claimed.

## Known gaps

Hardware and production firmware have not been exercised. The model
observes authenticated image requests, register ordering, mailbox traffic
and direct fence publication. It does not execute DSP instructions,
verify signatures or interpret a runtime program. The driver requires
a protected MCU, standard 4 KiB image headers and protocol v2 or later.
Direct per-core mode, sanitizer builds, post-quantum headers, secure
client allocation, automatic migration of running jobs and private
crash-dump interpretation remain outside this implementation.
