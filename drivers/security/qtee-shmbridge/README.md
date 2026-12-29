# halos-qtee-shmbridge

## Scope

Qualcomm QTEE shared-memory bridge activation, physical region registration
and page allocation. Host and hypervisor profiles use the firmware MP
service through `scm::Scm`. The host never authorizes a registration on
its own.

The vendor [bridge driver](https://github.com/LineageOS/android_kernel_oneplus_sm4350/blob/98a38783f42f5588bf00cd933e299aedc589bc10/drivers/firmware/qtee_shmbridge.c)
defines VM order, ownership flags, pool alignment and best-fit allocation.
The [vendor SCM calls](https://github.com/LineageOS/android_kernel_oneplus_sm4350/blob/98a38783f42f5588bf00cd933e299aedc589bc10/drivers/firmware/qcom_scm-smc.c)
and [upstream equivalents](https://github.com/torvalds/linux/blob/97d73c8251226cf27cc6656b4c542869bb8c69fa/drivers/firmware/qcom/qcom_scm.c)
agree on the create status and handle in a1 and a2, respectively. Delete
uses only the transport result.

SM8850 uses `Config::SM8850`, after
[qcom_tzmem.c](https://github.com/LineageOS/android_kernel_oneplus_sm8850/blob/b41ca28f591b992d4a6141c14f253877a6f2420a/drivers/firmware/qcom/qcom_tzmem.c).
The default pool carries the self-owner flag and no VM. A bridge that names
VMs carries no flag. The default pool of that kernel is 512 KiB. It counts
repeated registrations of one address, which this driver refuses.

## Layout and ownership

- `scm::bridge` checks page geometry, up to four distinct non-secure VMs
  and secure permissions, then packs the four service words.
- `Controller` serializes firmware operations, retains confirmed handles
  and refuses an overlapping region or a stale registration.
- `Slot` and `Entry` arrays bound concurrent leases and external mappings.
  The allocation table is sorted by physical offset. Best fit selects the
  lowest available address among equal-size gaps. Allocation and release
  scrub the complete rounded range and publish the zeroes.
- `Lease` and `Mapping` values belong to the controller that issued them.
  Generations detect stale copies when an address or handle is recycled.
  Keep these kernel-side and discard them when replacing the controller.

## Integrating

1. Map a dedicated physically contiguous, page-aligned region visible to
   the secure monitor. The caller chooses the size. The vendor default
   is 4 MiB. Supply empty tables and select the platform's ownership model.
2. Start the SCM transport and call `start`. This enables the bridge once,
   scrubs the pool and registers it. An unsupported bridge is reported to
   the caller. No allocation succeeds without a confirmed registration.
3. Use `allocate` and `view` for scoped DMA access. The returned
   `hw::dma::View` preserves typed access widths. Clients can use the
   `DmaBuffer` methods directly or `flush` and `invalidate` for a full lease.
   Complete all secure operations before `free`.
4. Use `register` only for authorized page ranges whose lifetime and cache
   maintenance the caller manages. Stop their users before `deregister`.
5. Return every lease and external handle, then call `stop`. A clean stop
   removes the default mapping and leaves the global service enabled.

A cancelled or lost call leaves the request in `pending()`. Retain the
memory through the original SCM continuation. Use `resolve` with its
service result or with proof it was never accepted. A duplicate live
handle requires a trusted secure-domain reset. Only call `after_reset`
once every mapping has been revoked and every client quiesced.

## Verification

| Tier | Evidence |
| --- | --- |
| T1 | 15 native tests including a bitmap property test, malformed inputs, all owner profiles, handle recycling, lost replies, cancellation, and a WASI round trip |
| T2 | Independent firmware decoder through the production SCM and SMCCC adapter, DMA and fence audits and removal at all 16 monitor accesses |
| T3 | Kani proofs for size rounding, optimal disjoint placement and stale generations. Scoped Miri tests use four property cases |

Debug x86-64 futures over the service model are Send. Measured sizes
are 584 bytes for start, 504 for register, 512 for deregister and 448
for stop. The Criterion allocation and release benchmark compiles.
No timing measurements were taken.

## Known gaps

The caller owns memory reservation, pinning, policy and device mappings.
The pool is a single dedicated extent. Additional registered extents
remain caller-managed. A lease is a lifetime ticket, and a completed
remote release still needs to be observed by the client before reuse.
The simulator cannot validate physical cache attributes or firmware
authorization on a device.
