# halos-gcip-runtime

Shared host-side ownership for Google DSP and TPU firmware. The image
parser and mailbox protocols live in `spec/gcip`. This subsystem covers
the platform resources those protocols depend on.

## Platform contract

A `Provider` belongs to one processor. It handles block power, thermal
presence, bounded DVFS requests and per-context translations. Reserve
identities and every physical aperture before use. Complete page-table
publication, necessary TLB invalidations and power acknowledgments before
reporting success. A reverse operation must be valid after an interrupted
or rejected forward request. Keep mappings pinned while operations remain
unconfirmed. `notify` accepts firmware events synchronously. It can enqueue
work for a different execution context and apply thermal or policy limits.

* `Power` enables the block before advertising thermal presence and a
  clock floor. Cleanup releases references in reverse order. A failed
  clock change invalidates the cached rate.
* `Window` owns page-aligned DMA storage with independently supplied
  physical and device addresses. It publishes staged bytes and zero-fill
  extents with a DMA write barrier, and synchronizes snapshots for the CPU.
* `Lease` checks exact host grants against the image configuration and
  rejects physical aliases, overlapping IOVAs, register payloads and
  unaddressable mappings. DSP IOVAs are 32-bit. TPU and physical spans
  can use 36 bits. Private image slots remain under the secure loader.
  Scratch mappings receive caller-assigned physical storage. Bind
  translations before attaching a context. Detach before unmapping it.
  Only active payload grants can authorize submission descriptors.
* `Signals` decodes reverse power notifications, handles unchanged fields
  separately, records fatal clients and coalesces telemetry and timeout
  masks. Full messages, including unknown extensions, reach the provider.

The owner serializes operations and retains each lease through explicit
release. Allocation, cross-domain ownership and synchronization of shared
payloads remain the caller's responsibility. A cancelled operation retains
its attempted effects for rollback.

## Validation

Linux anchors include `gcip-image-config.c`, `gcip-iommu*.c`, `gxp-vd.c`,
`edgetpu-device-group.c`, both `mobile-soc-gsx01.c` implementations and
their reverse KCI handlers. The model checks active translations,
permissions, power sequencing and recovery before or after side effects.

`scripts/check.sh -p gcip-runtime` passed 12 native tests, including
two generated properties, and five Kani proofs. Miri passed all 12.
The bind, release, enable and disable futures are Send and measure
136, 128, 176 and 120 bytes on x86-64 debug. The WASI example
`gcip_runtime_wasm_demo` exercises read-only translation and teardown.
Platform integration and silicon validation remain separate.
