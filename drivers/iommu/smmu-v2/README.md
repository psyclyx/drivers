# pure-smmu-v2

## Scope

[Arm SMMUv2](https://support.arm.com/documentation/ihi0062/dc)
AArch64 stage-1 DMA translation with 4 KiB tables, stream matching
and the Qualcomm v500 TBU. See the LineageOS
[Arm controller](https://github.com/LineageOS/android_kernel_oneplus_sm4350/blob/98a38783f42f5588bf00cd933e299aedc589bc10/drivers/iommu/arm-smmu.c)
and [Qualcomm backend](https://github.com/LineageOS/android_kernel_oneplus_sm4350/blob/98a38783f42f5588bf00cd933e299aedc589bc10/drivers/iommu/arm-smmu-qcom.c).
Shares the LPAE walker, table recycling, mapping preflight and TLB
request format with SMMUv3 in `iommu::arm`.

## Integration

Supply powered register views with native 64-bit MMIO and a mapped
length. `Config::cold` initializes a quiesced unit. `Config::v500`
preserves live firmware routes and restricts the tables to three
levels. Both fault unmatched streams. The platform can override
walk coherency, context attributes, ASID retention and timeouts.
Resolve the v500 auxiliary control register with `Policy::for_group`
before attaching the first master. Supply the group's stream keys and
the platform's `Actlr` ID, mask and value entries. The same value must
apply to every matching stream. A wildcard can intersect several rules.
Conflicting requirements fail before any context or route is changed.

Select a free bank with `domain`, supply page-aligned buffers, then
attach one or more non-overlapping stream keys. The ASID is the
bank index plus one. Keep page tables alive through detach and all
invalidation completions. Release firmware mappings explicitly
after draining their masters. A release that retires a firmware bank
keeps the bank in the shutdown set until the global barrier succeeds.
A partial cold reset likewise retains every slot and bank for retry.

Serialize TCU accesses and mask the interrupt around the worker's
acknowledge and resume. Obtain context and global captures with
`IrqHandle::take_irq` and `IrqHandle::take_global`. Retire split handles
before routing changes and recreate them afterwards. Captures carry
an opaque routing identity so identical fault syndromes after rebinding
cannot release a new stalled transaction. The worker verifies the
original fault cause cleared before issuing `RESUME`. For a timeout
or a dropped bank programming future, quiesce DMA, call `stop` and
wait for success before reusing any memory.

### DMA in another simulator

The model's `dma_pages` builds a `sim::DmaPages` snapshot from
`iommu::lease::Mapping` records for an installed stream. It issues
ECATS and device translations for the endpoints of each 4 KiB page
and verifies both against the expected physical target. It checks
write denial on read-only pages. Write-only grants expose only writes
through the snapshot. The model supports unprivileged RAM here.

After activation, install the completed snapshot on the bus of the
device model. Stop DMA before clearing it and recapture after any
stream, table or permission change. The snapshot has no live link
to subsequent invalidations. An empty snapshot blocks device DMA.

## Verification

| [T1 properties](tests/device.rs) | [T2 model tests](tests/) | [T3 Kani proofs](src/proofs.rs) |
| --- | --- | --- |
| Stream matching and shared controls | Context ownership and translation faults | TLB invalidation and match overlap |

Twenty-three tests cover extended IDs, handoff, wildcard ACTLR selection,
retargeting and sharing, empty-root publication before initial mapping,
translation caching, VA and bank invalidations, standard ATS, faults with
and without a bus error, a hypervisor that rewrites routes, TBU ownership,
recovery, cancellation and snapshot permissions. The audit repeats
the translation and fault path with removal at 150 MMIO boundaries.
WASI runs a translated read through the same table bytes as the
hardware model, then faults after unmap. Kani checks wildcard
intersection, geometry, ACTLR agreement and VA operand packing. Criterion covers those two
operations. On x86-64 with zero MMIO, Send futures measure 528 bytes
for start, 808 for attach, 520 for invalidate, 544 for ECATS, 680
for detach and 488 for stop.

## Known gaps

This implementation covers stream matching and non-secure stage 1.
Stream indexing, stage 2, nested translation, AArch32 formats and
performance/debug buses are outside that path. The model caches
leaf translations. It has no speculative hardware walker.

Handoff, route reclaim, attach, mapping and detach have run on an
SM4350 (Snapdragon 480) with its hypervisor in place, for one USB
controller. TBUs, stalls, cold reset and power sequencing still need
validation on silicon.
