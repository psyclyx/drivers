# halos-sysmmu-v9

## Scope

Implements the Samsung v9 system and PCIe memory translation blocks,
including 32- and 36-bit virtual spaces, 36-bit physical addresses,
VM contexts, private MMU stream tables and both IRQ paths. Based on
[samsung-iommu-v9.c](https://github.com/LineageOS/android_kernel_google_gs-6.1_google-modules/blob/25a95e4a29816368c4877c42d7c6865a75236164/soc/gs/drivers/iommu/samsung-iommu-v9.c),
[samsung-iommu-fault-v9.c](https://github.com/LineageOS/android_kernel_google_gs-6.1_google-modules/blob/25a95e4a29816368c4877c42d7c6865a75236164/soc/gs/drivers/iommu/samsung-iommu-fault-v9.c)
and [exynos-pcie-iommu-zuma.c](https://github.com/LineageOS/android_kernel_google_gs-6.1_google-modules/blob/25a95e4a29816368c4877c42d7c6865a75236164/soc/gs/drivers/iommu/exynos-pcie-iommu-zuma.c).

## Integration

Supply the powered 64 KiB aperture and the mask of VM IDs owned by
the platform. Stream settings affect the selected PMMU across VMs.
Use `Stream::decode` with the PMMU number, stream index and four
configuration words. As in `samsung_sysmmu_v9.h`, a system match has
a validity bit and optional stage-2 prefetch. The PCIe format omits
both. Supply zeros for the default slot's three match fields. Reserved
encodings and out-of-range slots fail before activation. Start and
resume verify both SID words before enabling the match. A full-width
all-ones SID or mask gets a separate presence check. The driver
restores the selector even after a programming error if the unit is
still present.

Each domain owns a 256 KiB root and an adjacent array of 1 KiB
second-level tables. The root and pool can have separate bus addresses.
The blocking root is immutable and can be shared. Program only drained
masters and ensure they stay idle through shutdown. A stopped unit
may bypass translation.

Attach and detach by VID using the IOMMU traits, or use the controller's
mask interfaces. A failed map or unmap leaves the table unchanged.
Pass a flush to every controller sharing the root before calling
`flushed`. Use the PCIe geometry for PCIe domains. Split interrupt
handles are read-only. Resolve a fault, synchronize and acknowledge
the captured record in a worker. Secure faults require a separate
`smccc::Monitor` and secure register base.

## Verification

| [T1 properties](tests/) | [T2 model tests](tests/) | [T3 Kani proofs](src/proofs.rs) |
| --- | --- | --- |
| Stream fields and address coverage | Page tables and invalidation | Leaf descriptors and range bounds |

`sysmmu_v9_model::dma_pages` uses the programmed model to check
direction-specific physical endpoints of each 4 KiB page and capture a
`sim::DmaPages` route for another simulated master. Supply a device-base
function and a translation closure for any upstream aperture. Remove
the snapshot and recapture after changes to mappings, permissions or
routing. A separate model test rejects inactive translations, changed
bridge addresses, stale backing and writes to read-only RAM.

For shared domains the model's `protected::Group<N>` places N pairs of
SysMMU and [S2MPU](../gs-s2mpu/README.md) on one simulated table bus.
Pass `Group::registers` views to the real controllers and bind their
VIDs. Use `iommu::inv::Group` for a lease spanning all translators.
Use `gs_s2mpu::sync_group` for the protection tables. The model takes
post-routing stream IDs, so the caller supplies the resulting VID, SID,
PMMU and AXI ID per port. `Group::dma_pages` checks both ends of each
page in every permitted direction through all ports. A mismatch,
bypassed unit or permission failure rejects the snapshot. A stage fault
appears on that unit's IRQ path. Clear the snapshot before changing
translations or permissions. Two model tests include read-implies-write
translation with independent read-only protection, revocation, mismatched
roots and disconnection.

Sixteen driver tests cover table ownership, atomicity, permissions, cached DMA,
multi-VID invalidation, both IRQ paths, failed register writes, firmware
call arguments, large private and shared TLB arrays, selector recovery
and resume after power loss. The PCIe audit covers
removal at 199 MMIO boundaries. Four Kani proofs check range alignment,
inclusive invalidation, stream fields and physical address recovery. The WASI example
translates a 36-bit address then faults after detach. Criterion covers
invalidation and leaf conversion. Hardware operations are synchronous.
On x86-64 with zero MMIO, the IOMMU trait futures are Send and measure
40 bytes for attach and 32 each for detach and invalidate.

## Known gaps

Only context zero of each VM is configured. Stream routing and power
domains remain with the platform. Repeated mappings are rejected, so
a layer sharing a PCIe buffer must own its reference count. The model
uses a leaf cache with immediate invalidation and no speculative walks.
Silicon timing, secure firmware and AXI stream wiring remain untested.
