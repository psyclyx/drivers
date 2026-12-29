# halos-video

Device-independent video session types and ownership of bounded DMA
frame queues. Stateful decoders may need a picture long after display
and encoders can return their source buffers out of submission order.

## Scope and Linux references

The ownership rules cover Samsung `exynos/mfc/mfc_queue.c` and
`mfc_core_isr.c` dynamic display-picture buffers and Qualcomm
`msm/vidc/msm_vidc_common.c` buffer completion and
`handle_release_buffer_reference`. Firmware IDs, register formats,
codec profiles and physical surface layouts belong to each driver.

## Layout and ownership

- `format` defines elementary stream types, direction, coded size,
  visible crop and rational rates including fixed-point conversion.
- `arena` validates nonempty 32-bit DMA windows and relative spans.
  A cursor partitions a window with alignment on bus addresses.
- `queue` owns one DMA arena and up to 64 simultaneously live frames.
  The `Session` trait supplies client-side views for each port.

A reservation names a unique generation and a hardware slot.
Overlapping ranges and aliases across generations are rejected.
Submission hands the slot to the device. A delivered frame can be
read through the client view. Firmware retention keeps it read-only
until both the client and the device release it, in either order.
The backend can drop references individually or by a hardware mask.

## Integrating

Give each queue a disjoint DMA allocation. Use a power-of-two slot
alignment sufficient for the codec and the platform cache line. Reserve
an aligned `Span`, fill it with `Client::write` as needed and submit
the ticket to the codec driver. A driver validates all staged frames
before publishing any of them. Publish associated control data with
the required barriers before the doorbell.

For hardware-synchronized inputs, a codec backend can lend a
published slot to an upstream engine through `Queue::device_view`.
The view holds an exclusive queue borrow, limits access to the
ticket extent and delegates cache maintenance to its original
mapping. Keep both mappings live and stop the producer before
returning the view. This API is unavailable through `Client`.

The backend validates firmware replies and calls `Queue::complete`
with a payload offset relative to the slot. A show-existing request can renew a released read lease with `present_reference`. The client reads relative
to that payload and releases the ticket. Keep live mappings intact
when moving queue state with `into_parts` and `from_parts`. Only use
`withdraw` or `reset` after the backend has stopped device access.
`resubmit` queues a released reference again, for firmware that itself
delays the write until its last read.

## Verification

| Component | Tier | Evidence |
| --- | --- | --- |
| Geometry, rates and DMA intervals | T3 | Wide arithmetic, absolute alignment and rate properties, crop and aperture boundaries |
| Queue ownership | T3 | Delayed presentation, independent releases, repeated reference presentation, high slot bit, restoration, reset and invalid transitions |
| DMA ordering | T3 | Simulated device copy and clean fence and sync audits across an intervening doorbell |
| Invariants | T3 | Eight Kani harnesses for ranges, cursor placement, crop bounds, reference lifetime and invalid completions |

Seventeen tests include four generated properties. The Criterion target
compiles a reference-picture round trip. No benchmark numbers are
available. Queue operations are synchronous.

## Protected buffers

`Memory` accepts both ordinary `hw::DmaBuffer` allocations and
`Protected<L>`, a device-only IOVA with an exclusive allocator lease.
The `Protected` and `Allocation` types specialize the shared
`hw::dma::memory` owners with a checked 32-bit `Arena`. The same lease
can move to a compatible image engine after quiescence.
The platform initializes and protects such buffers before use. It owns
their coherence and synchronization with other secure engines. The
driver retains each lease, validates the same ranges as a normal
allocation, and fences command publication and completion. Restoring
queue state across protection domains fails even for matching IOVAs.

Generic `Session` clients calling `write` or `read` require
`S::Buffer: video::Mappable`. Statically protected storage has neither
method. For codecs supporting both domains, `Allocation<D, L>` holds
either an ordinary buffer or a secure lease. Each read or write checks
the actual variant and rejects protected storage with `Error::Ownership`
before touching memory. A direct `device_view` still requires
`D: hw::DmaBuffer`. Sessions can still reserve and release tickets, report byte
ranges, and retain references without a CPU mapping. Engine and
firmware protection are separate responsibilities of each driver.

## Known gaps

These queues require one contiguous IOVA per port and one contiguous
slot per picture or packet. They do not schedule codecs, import external
fences or infer a firmware-specific reference mask. Serialize client
operations and hardware completions externally. No hardware access or
device discovery occurs here.
