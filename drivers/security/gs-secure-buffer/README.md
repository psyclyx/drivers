# halos-gs-secure-buffer

## Scope and Linux files

Samsung DMA heap protection on Trusty systems. This driver manages
device addresses, physical chunk ownership and the firmware grant.
The kernel allocator supplies the pinned physical storage.

| Operation | Code | Linux |
| --- | --- | --- |
| Sizing and zeroing | `Config::layout`, `reserve` | [Chunk heap](https://github.com/LineageOS/android_kernel_google_gs-6.1_google-modules/blob/25a95e4a29816368c4877c42d7c6865a75236164/soc/gs/drivers/dma-buf/heaps/samsung/chunk_heap.c), [CMA](https://github.com/LineageOS/android_kernel_google_gs-6.1_google-modules/blob/25a95e4a29816368c4877c42d7c6865a75236164/soc/gs/drivers/dma-buf/heaps/samsung/cma_heap.c), [fixed GCMA](https://github.com/LineageOS/android_kernel_google_gs-6.1_google-modules/blob/25a95e4a29816368c4877c42d7c6865a75236164/soc/gs/drivers/dma-buf/heaps/samsung/gcma_heap.c), [carveout](https://github.com/LineageOS/android_kernel_google_gs-6.1_google-modules/blob/25a95e4a29816368c4877c42d7c6865a75236164/soc/gs/drivers/dma-buf/heaps/samsung/carveout_heap.c) |
| Device address | `Placement`, `release` | [Secure IOVA pool](https://github.com/LineageOS/android_kernel_google_gs-6.1_google-modules/blob/25a95e4a29816368c4877c42d7c6865a75236164/soc/gs/drivers/iommu/samsung-secure-iova.c) |
| Exclusive transfer | `lend`, `reclaim` | [Buffer protection](https://github.com/LineageOS/android_kernel_google_gs-6.1_google-modules/blob/25a95e4a29816368c4877c42d7c6865a75236164/soc/gs/drivers/dma-buf/heaps/samsung/secure_buffer.c) |
| DMA window | `window`, `dynamic` | [Heap mapping](https://github.com/LineageOS/android_kernel_google_gs-6.1_google-modules/blob/25a95e4a29816368c4877c42d7c6865a75236164/soc/gs/drivers/dma-buf/heaps/samsung/heap_dma_buf.c), [heap flags](https://github.com/LineageOS/android_kernel_google_gs-6.1_google-modules/blob/25a95e4a29816368c4877c42d7c6865a75236164/soc/gs/drivers/dma-buf/heaps/samsung/samsung-dma-heap.h) |

## Integration

Keep a single `Controller` for all protected heaps in the same secure
domain. Its slot count limits simultaneous reservations. Use one Trusty
endpoint for the domain. Both survive until the last release.

1. Supply the heap's protection ID and effective power-of-two alignment.
   Contiguous video heaps add 512 bytes before alignment. Chunk heaps
   round directly to the chunk size as in `chunk_heap_allocate`.
2. Allocate exactly the returned number of physically contiguous chunks,
   one `DmaBuffer` per chunk, and a separate `Segment` scratch entry per
   chunk. The buffer addresses must be physical and the pages must stay
   pinned. `reserve` checks the whole request, clears the pages and
   synchronizes them. Reserve fixed firmware ranges first.
3. For a static allocation, call `lend` to submit the scatterlist through
   [Trusty](../trusty-smc/). Only a successful FF-A loan produces the
   single secure device window. Pass the opaque lease along with that
   window to the IOMMU-backed consumer. The high word of the firmware
   tag is the secure IOVA and the low word is the protection ID.
4. Drain the consumer before `reclaim`. On denial retry the same handle.
   Never recycle memory or the IOVA on a lost reply. `after_reset` requires
   external confirmation that all grants were revoked and all users
   stopped. An unused reservation can go directly to `release`. Release
   returns the scrubbed backing pages and scratch and invalidates the key.
   Dropping an outstanding lease or the allocator cannot revoke a loan.

For dynamic heaps, the external mapping owner can use `dynamic` to
retrieve the reservation and physical list. It owns the separate mapping
protocol and must unmap the buffer before release. This path never grants
a static protected window.

The 32-bit window spans `0x4000_0000` through `0xffff_ffff`. The Rust
allocator uses byte alignment capped at the 16 MiB security granule. The
vendor pool passes a page count to a byte-alignment interface. Uniformly
64 KiB-aligned heaps naturally preserve their alignment. Mixed sizes can
leave different gaps.

## Verification and limits

T1 property tests cover layout and tag encoding. T2 exercises first fit,
fixed placement, overlap rejection, stale keys, lookup across discontiguous
pages and quarantine. The independent service model can lose replies
and duplicate handles. The FF-A integration test lends 253 pages across
a fragment boundary through the Trusty SMC model. The monitor audit
checks fences and synchronization and sweeps 16 removal positions.
T3 proofs check size, aperture and tag packing. The WASI demo spans two
chunks and reclaims the grant. All operations are synchronous.
Criterion covers sizing and packing. Firmware enforcement, cache behavior
and the actual secure context require physical validation.
