# halos-qcom-tzlog

Qualcomm host-visible TrustZone, hypervisor and QSEE application
diagnostics. A reader holds a private scratch buffer and cursor. The
driver emits structured counters and bounded bytes without printing
firmware content. Access policy, log retention and authorization of
readers belong to the host.

## Integrating

1. Call `Features::query` through an active SCM transport. An unsuccessful
   protection query fails the operation. Direct monitor access is disabled
   on encrypted firmware. Hypervisor accounting is independent.
2. Use the host's approved, read-only monitor or hypervisor mapping
   with `Controller::new`. Validate any IMEM-advertised address and size
   against the reserved regions before mapping. Start the reader and call
   `snapshot` with space for the entire region. The identity and structural
   fields are rechecked after copying. Retry a changed snapshot.
3. Read VM labels, boot, power-collapse, PSCI, reset, wake, interrupt and
   stage-2 fault counters from the snapshot. Use a separate `Cursor`
   per producer and consumer. A lap beyond capacity skips to the oldest
   safe byte, returning the number lost. Reset cursors on firmware restart.
   Legacy text ends at the first NUL or the declared boundary. A zero
   legacy length uses the remainder of the mapping. A rotating ring
   always needs a positive length.
4. For QSEE, provide page-aligned physically contiguous coherent memory.
   Hold a [shared memory bridge](../../security/qtee-shmbridge/) lease where
   required by firmware. Use `Shared::register` for the long-lived
   application ring. Read public data through `applications`. Use a
   separate area for `export` on encrypted firmware. The exported envelope
   remains opaque.
5. Keep registered and uncertain allocations and upstream mappings
   pinned. The Linux service defines no unregister operation. Retain the
   owner across cancellation. Call `after_reset` only after confirming
   that firmware can no longer access the pages, then recover the memory
   with `into_buffer`. The host must clear discarded snapshots, exported
   data and returned memory before reuse.

## SM8850

The `qcom,tz-log` node works with the tables above. Its firmware answers
`Features::query_status`, which can also deny direct access without
encryption, and an export says whether it wants everything
(`Shared::export_all`) or only what is new (`Shared::export`). The
reference is `tz_log/tz_log.c` of `securemsm-kernel` in the
[SM8850 modules](https://github.com/OnePlusOSS/android_kernel_oneplus_sm8850-modules).
The log of the Trust Management Engine comes from
[qcom-tme](../../security/qcom-tme/). The node names no resource manager log.

## Sources

The LineageOS [firmware diagnostic driver](https://github.com/LineageOS/android_kernel_oneplus_sm4350/blob/98a38783f42f5588bf00cd933e299aedc589bc10/drivers/firmware/qcom/tz_log.c)
describes the tables and ring formats. The [SCM implementation](https://github.com/LineageOS/android_kernel_oneplus_sm4350/blob/98a38783f42f5588bf00cd933e299aedc589bc10/drivers/firmware/qcom_scm-smc.c)
and [service IDs](https://github.com/LineageOS/android_kernel_oneplus_sm4350/blob/98a38783f42f5588bf00cd933e299aedc589bc10/drivers/firmware/qcom_scm.h)
define feature queries, QSEE registration, protection and encrypted
export. Diagnostic versions 9.2 through 9.4 use wide cursors.

## Verification

[T1 properties](tests/firmware.rs) cover table parsing and byte streams.
[T2 model tests](tests/) cover concurrent publication and SCM access.
[T3 Kani proofs](src/proofs.rs) cover version fields and ring bounds.

| Component | Evidence |
| --- | --- |
| Tables | Legacy, current and hypervisor layouts, randomized malformed offsets, lengths, CPU bounds, 32-bit and 64-bit IRQ counters |
| Producer snapshots | Race injection, full revolution, rollover, partial reads, overrun and randomized stream replay |
| SCM | Real SCM controller and simulated endpoint, both public application layouts, opaque export, rejected, lost and cancelled calls |
| MMIO and DMA | Fence and synchronization audits, removal at 144 image accesses and 34 monitor boundaries over three service scenarios |

Thirteen tests and three Kani harnesses cover version selection, cursor
fields and ring bounds. A host comparison used the LineageOS C record
definitions to generate 26,936 synthetic pages across the three boot
and interrupt layouts and the hypervisor ABI. All 121,212 CPU records
and 1,938,816 interrupt counts matched. The C aggregate pads the
interrupt array for 64-bit alignment. As in `_disp_tz_interrupt_stats`,
the count is read at the reported table offset minus four bytes.

The feature query, registration and export futures
measure 216, 336 and 344 bytes over the scripted endpoint on debug
x86-64. The benchmark builds counter access. The WASI example reads
warm-boot accounting.

## Known gaps

No physical or production firmware tests. The monitor ABI supports
up to eight CPUs, sixteen VM labels and thirty-two interrupt records.
Firmware may update individual counters independently. Polling, real-time stamps,
decryption and kernel debug file interfaces are outside the driver.
