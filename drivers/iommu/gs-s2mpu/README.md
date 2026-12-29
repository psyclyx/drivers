# halos-gs-s2mpu

## Scope

Controls a Google v9 stage-2 memory protection unit at the privilege
level that owns it. It assigns up to eight virtual IDs, programs identity
permissions on a 36-bit physical aperture, invalidates cached permissions
and captures per-VID faults. Reference implementations are
[io-mpt-s2mpu.c](https://github.com/LineageOS/android_kernel_google_gs-6.1_google-modules/blob/25a95e4a29816368c4877c42d7c6865a75236164/soc/gs/drivers/soc/google/pkvm-s2mpu/common/hyp/io-mpt-s2mpu.c),
[s2mpu.c](https://github.com/LineageOS/android_kernel_google_gs-6.1_google-modules/blob/25a95e4a29816368c4877c42d7c6865a75236164/soc/gs/drivers/soc/google/pkvm-s2mpu/common/hyp/s2mpu.c) and
[pkvm-s2mpu-faults-v9.c](https://github.com/LineageOS/android_kernel_google_gs-6.1_google-modules/blob/25a95e4a29816368c4877c42d7c6865a75236164/soc/gs/drivers/soc/google/pkvm-s2mpu/pkvm-s2mpu-v9/pkvm-s2mpu-faults-v9.c).

## Integration

Supply powered non-secure registers and the VID mask routed by the
upstream stream mapping unit. Select embedded synchronization, external
stage-2 windows or status polling. This requires exclusive control of
the unit. A hypervisor already owning the registers must perform those
operations itself.

Each domain starts blocked. Whole GiB grants need no secondary memory.
Supply a pinned and protected secondary table per GiB for finer grants.
Use an 8 KiB table for 64 KiB granules or a 128 KiB table for 4 KiB
granules, aligned to its length. Physical GiB 4 through 33 remain
inaccessible. One domain can serve multiple VIDs and units. Use
`sync_group` to issue invalidations to all attached units, then give
the token back to `Domain::complete`. Do not reuse memory before
successful completion. The caller supplies domain IDs unique across
outstanding bindings.

Keep clients quiescent through start, binding and shutdown. Suspend
and resume both block DMA. Reattach before restarting clients. After
failed or cancelled setup, stop the affected clients, retain tables and
reestablish deny-all protection with `stop`. A pending range barrier can
be drained by calling `complete` again.

Quiesce each affected master and drain its faults before binding changes.
Obtain events through `IrqHandle::take_irq` and pass them to `on_irq` on
the same controller. Retire a split handle before changing a VID binding
or power state. A queued event keeps an opaque identity for its VID.
Rebinding that VID invalidates it even if the same domain returns.
Permission updates and changes to other VIDs leave it valid. An unread
hardware fault returns `Invalid::FaultPending` on attach or detach.
`stop` still denies the entire unit after a partial binding change,
with a pending fault or with a malformed syndrome. After restart any
surviving hardware syndrome is unbound until collected.

## Verification

| [T1 properties](tests/tables.rs) | [T2 model tests](tests/) | [T3 Kani proofs](src/proofs.rs) |
| --- | --- | --- |
| Permissions against a flat reference | Protection transitions and faults | Context and table indexing |

Fourteen tests cover descriptor splitting and recompression, randomized
permissions, transaction atomicity, device-side DMA, stale permissions,
two-unit invalidation, IRQ decoding, delayed and lost syncs, stuck status,
power loss and removal over 331 MMIO accesses. Four Kani harnesses check
slot indexing, context assignment, permission words and interval masks.
The WASI demo revokes a read grant and reports a permission fault.
Criterion covers lookup and granular edits. With zero MMIO on x86-64,
the Send futures measure 648 bytes for start, 616 for attach, 600 for
invalidate, 568 for completion and 640 for suspend, resume and stop.

The model's `enabled(vid)` query distinguishes protection from bypass
and disconnection. The [SysMMU model](../sysmmu-v9/README.md) also uses
this check to combine first-stage translation with S2MPU permissions on
one table bus.

## Known gaps

The platform owns SSMT stream routing, authorization, clock and power
control. Older v1 and v2 layouts and secure-world diagnostics are outside
this controller. The model has no timing guarantees for real silicon.
