# halos-qcom-secure-buffer

## Scope

Qualcomm hypervisor ownership changes for a contiguous extent or disjoint
physical scatter list. The driver tracks the host's effective permissions
on every section through sharing, reassignment, rollback and restoration.

The [vendor driver](https://github.com/LineageOS/android_kernel_oneplus_sm4350/blob/98a38783f42f5588bf00cd933e299aedc589bc10/drivers/soc/qcom/secure_buffer.c)
defines the 32-section limit, strict 2-MiB aggregation threshold, VM
permission defaults and uncertain ownership after a failed call.
The [VM IDs](https://github.com/LineageOS/android_kernel_oneplus_sm4350/blob/98a38783f42f5588bf00cd933e299aedc589bc10/include/soc/qcom/secure_buffer.h)
and [SCM memory assignment ABI](https://github.com/LineageOS/android_kernel_oneplus_sm4350/blob/98a38783f42f5588bf00cd933e299aedc589bc10/drivers/firmware/qcom_scm-smc.c)
supply the service vocabulary.

## Layout and ownership

- `Config::batches` validates all extents before producing the first
  batch. Input order is preserved. A single section reaching or exceeding
  the aggregation threshold travels alone.
- `Config::grant` implements the named VM profiles, including display,
  optional read-only camera preview and compute DSP permissions.
  Explicit grants permit a platform-authorized alternative.
- `Controller` borrows the physical list and grant tables. It owns only
  the descriptor buffer. `scm::memory::assign` synchronizes and submits
  the region list, source IDs and destination permissions. The caller
  remains responsible for the actual payload pages and cache state.
- The monitor model independently decodes the descriptors on the DMA
  bus and records each section's VM list. It can accept a partial batch
  and still report an error.

## Integrating

1. Pin all physical sections, quiesce their users and supply the actual
   initial grants. Each extent covers whole pages. Size a separate
   64-byte-aligned monitor-visible area with `Config::scratch_bytes` for
   both directions and every ownership transition.
2. Use `assign` to complete a transfer, or `begin` and `step` to schedule
   one monitor request at a time. `grants` and `host_permissions` expose
   confirmed permissions. Only make pages available to clients once the
   transition and required platform cache operations have completed.
3. After an error or cancellation, `pending` identifies the quarantined
   batch. Neither a retry nor rollback may proceed until trusted firmware
   evidence establishes a uniform result. Then `resolve` records the
   result and `resume` finishes the transfer. Alternatively, `rollback`
   restores the previous grants on the confirmed prefix in reverse order.
   Mixed or unverifiable results require independent restoration of all
   original grants before `after_restore`.
4. Stop clients and use `stop` to restore the original table. Keep scratch
   memory pinned until all continuations have completed.

## Verification

| Tier | Evidence |
| --- | --- |
| T1 | 15 native tests including property-based batching, unsorted and overlapping extents, 64 VM IDs, permission-only changes, partial failures and cancellation. WASI checks assignment and restoration |
| T2 | Production SCM and SMCCC with descriptors in a QTEE bridge lease, DMA and fence audits, and surprise removal at all 20 monitor accesses |
| T3 | Four Kani proofs cover page disjointness, progress in either direction, permission profiles and quarantine visibility. Scoped Miri passed with four property cases |

Debug x86-64 futures are Send over the scripted service transport.
Assignment uses 424 bytes, step 320, resume 376, rollback 408 and stop
408. The Criterion planning and transfer target compiles. No timings
were measured.

## Known gaps

The platform supplies physical mappings, authorization, remote
quiescence and the initial ownership evidence. It mirrors confirmed
results into its page allocator and enforces memory isolation. The
monitor model cannot verify hypervisor behavior or cache attributes on
physical hardware. The shared SCM owner mask supports VM IDs 0 to 63.
