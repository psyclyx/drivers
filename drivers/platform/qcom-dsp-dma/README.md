# halos-qcom-dsp-dma

Data-buffer mappings for Qualcomm audio and FastRPC clients. Linux
references include
[msm_audio_ion.c](https://github.com/LineageOS/android_kernel_oneplus_sm4350/blob/98a38783f42f5588bf00cd933e299aedc589bc10/techpack/audio/dsp/msm_audio_ion.c)
for stream tags, shared buffers and IOVA placement, and
[adsprpc.c](https://github.com/LineageOS/android_kernel_oneplus_sm4350/blob/98a38783f42f5588bf00cd933e299aedc589bc10/drivers/char/adsprpc.c)
for context-bank tags and shared argument pages. For the OnePlus 15
(SM8850) they were compared with `audio-kernel/dsp/msm_audio_ion.c` and
`dsp-kernel/dsp/fastrpc.c`. The audio tag is the same. The device tree of
the phone keeps the IOVAs below `0x18000000` for others
(`audio_cnss_resv_region`), so its aperture starts above. FastRPC has the
bank at bit 56: use `Window::fastrpc_wide`, or `Port::iova` with
`Space::Wide`. Some of its banks take 34 bits (`ubs`), but all IOVAs here have 32.

## Integration

1. Set up an SMMU domain and attach the authorized stream using the
   platform IOMMU driver. Reserve the DSP IOVA aperture in the host
   allocator. Construct a `Window` from the aperture, stream identifier
   and firmware SID mask. Audio uses `sid & mask`. FastRPC uses the low
   four SID bits. Neither tag is part of the hardware IOVA.
2. Supply a mutable slot table, domain and invalidation channel to
   `Controller::new`, then call `start`. Keep one owner for this domain
   while the controller is attached. The driver accepts mapped lengths
   up to a 32-bit byte count in whole domain pages of at least 4 KiB.
3. Reserve an entire pinned allocation with `reserve`. In the contiguous
   case the original buffer address is physical. For a DMA-BUF import
   provide a `Request::physical` slice containing the physical extents
   in logical order. They must exactly cover the host buffer. The driver
   rejects misalignment, aliases and out-of-range IOVAs before editing
   page tables. Permissions always include `NOEXEC`. Account for access
   rights actually representable by the selected page-table format.
4. Await `map`, then use `port` or `ports` for independent client loans.
   `Port::tagged` produces an AVS address for `q6audio::Mapping` or other
   Q6 clients. For `qcom_fastrpc` use `Port::iova` with a matching
   `Space::Bank` so the client adds the tag exactly once. The adapter
   preserves typed host accesses and cache maintenance. The service
   driver owns cache synchronization between successive transfers.
5. Quiesce the client, release its firmware mapping, and end the loan
   before `unmap`. Only `take` returns the allocation. A ticket belongs
   to the table that issued it and expires when its buffer is returned.
   Stop the controller before detaching the domain.

## Recovery

The controller records every accepted extent and retains any pending
invalidation. If an operation fails or its future is dropped, inspect
`pending` and `state`. A partial map can resume or roll back via
`unmap`. An interrupted unmap continues in reverse order. With a pending
invalidation, reconcile the channel before retry. Use `transport` to
quiesce, stop and restart a failed SMMU and reattach the same domain.
Keep clients, pages, VM grants, the IOVA reservation and controller
pinned until all outstanding invalidations complete. An unrecoverable
channel requires platform recovery.

## Verification

| Component | Tier | Evidence |
| --- | --- | --- |
| Address and page bounds | T3 | Six Kani checks, interval properties and wire differential against FastRPC and Linux tag rules |
| Mapping and retirement | T2 | Separate page-table and device views, disjoint scatter pages, simultaneous loans, rejection, cancellation and retry |
| SMMUv2 v500 | T2 | Cross-page DMA in both directions, stale translation retirement, recovery after timeout or cancellation, sync and fence audits and surprise removal at 118 MMIO accesses |
| Service clients | T2 | Production AVS command exchange for five service mappings and a FastRPC attach, invocation with shared output and release |

Tests of Q6 audio, voice, listen and SEE use the optional
[`v500` fixture](model/src/v500.rs). It creates guarded, nonidentity
8 KiB loans in a real v500 driver and model pair. `audio` presents
tagged host addresses. `fastrpc` supplies a bank number separately so
the client can tag its wire records and its peer can check the bank
before each transaction. Both route device requests through a
permission-aware snapshot of verified ECATS translations and page
walks. The Q6 tests use `assert_reclaimed` to verify that each return
synchronizes the original physical range exactly once in the expected
order and after an acquire fence. After the client has quiesced, the fixture unmaps every loan
and verifies translation faults at both ends before returning memory.

All 22 native tests passed, including a Miri run with four randomized cases per property. On x86-64, the Send futures for map and
unmap measure 752 and 728 bytes with SMMUv2, ZeroMmio and HostDma.
With the software domain they measure 352 and 328 bytes. Both checks
use NopHal. The WASI demo maps a buffer, performs a simulated DSP read and verifies
that retirement blocks further access. The Criterion address benchmark
compiles without timing measurements.

The host supplies authorization, translation resources, data buffers,
scatter metadata, physical addresses, IOVA allocation, secure VM grants
and client coordination. A platform without translation can pass its
original DMA buffers directly to the DSP clients. No hardware or signed
firmware was used in verification.
