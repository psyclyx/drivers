# halos-dma (`dma`)

## Scope

The DMAengine client and provider boundary from Linux
`include/linux/dmaengine.h`. The crate describes a single memory copy,
peripheral scatter list or cyclic submission. It validates lengths, bus
addresses, overlap, FIFO width and period alignment. `Cyclic` maps a
sampled memory pointer back to the last completed period.

## Integration

The caller binds a provider channel and request line. It maps and
synchronizes payloads and owns all memory through a successful stop or
completion. `Channel` accepts borrowed scatter metadata. Providers copy
that metadata or compile it into descriptor storage before returning.
No payload memory is dereferenced through the trait. The provider owns
submission fences, interrupt service and descriptor DMA. An adapter
implementing `Channel` can use a hardware-specific error through
`ChannelError`.

For continuous playback, sample `position` after each period event,
refill completed periods and synchronize the modified ranges for the
device. Account for hardware prefetch. Interrupt bits may coalesce,
so the caller must sample often enough to disambiguate revolutions.
The API does not schedule queues, reserve channels, share mappings
between IOMMUs or assign physical request lines.

`Payloads` checks two disjoint staging buffers before use. `source` and
`target` synchronize just the checked prefix for the device. After a
receive completion, synchronize for the CPU before copying bytes out.

## Concurrent finite channels

`Finite` lets a peripheral owner drive multiple leased DMA channels
through one provider. Queue a contiguous buffer on each active lease
before enabling requests. Poll only these channels and halt each of
them after completion or cancellation. The provider retains the lease
until the platform explicitly releases it. The `dma-model` bank checks
completion isolation, a failed halt and retry, and device removal.

## Paired serial transactions

`gpi::Engine` describes the Qualcomm DMAengine slave extension from
[msm_gpi.h](https://github.com/LineageOS/android_kernel_oneplus_sm4350/blob/98a38783f42f5588bf00cd933e299aedc589bc10/include/linux/msm_gpi.h) and
[qcom-gpi-dma.h](https://github.com/torvalds/linux/blob/master/include/linux/dma/qcom-gpi-dma.h).
A single request programs a serial transaction using two channels. It
can include inline transmit data, DMA payloads, clock and target fields,
and an explicit lock or unlock for shared sequencers. Clients poll for
notifications and a terminal completion. Keep payloads mapped until
completion or successful stop.

## BAM pipes

`bam::Engine` is the system-memory interface from Linux
`include/linux/msm-sps.h` and `include/linux/dma/qcom_bam_dma.h`.
Consumer and producer queues retire independently. The consumer
accepts data and command elements, including lock and unlock. The
producer can complete a short transfer or signal end of transfer.
Call `free` before submitting a batch and `poll` once per descriptor
to recover ownership. `scatter` preflights destination capacity and
splits data at a caller-selected limit.

The native format carries 36-bit DMA addresses. Provider hardware and
the caller's DMA domain may impose a narrower limit. Keep command
memory and every register-read destination mapped and synchronized.
The peripheral supplies the address window above bit 23 of a command
register. Stop successfully before reclaiming memory abandoned by an
error. `dma_model::bam::Model` models finite backpressure, short
completions, stop latency and removal without accessing the payload.

## Verification

The no_std crate has 15 integration tests including six proptests.
Seven Kani harnesses cover staging ranges, split payloads, command elements, extended DMA addresses,
inline payloads, FIFO burst bounds and four-period completion geometry
for power-of-two periods through 32 KiB. The channel model
simulates finite and cyclic progress with cancellation latency and fault
injection. The `dma_wasm_demo` example runs in Wasmtime. Provider drivers
test register ordering, DMA publication and removal on actual controller
models.
Miri ran all 15 client-side tests with four cases per property.
