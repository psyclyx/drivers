# halos-qcom-bam (`qcom_bam`)

Paired system-mode DMA queues for Qualcomm Bus Access Manager hardware.
The runtime dependencies are `dma` and `hw`.

## Scope and sources

| Linux source | Implementation |
|---|---|
| `drivers/dma/qcom/bam_dma.c` | v1.4, v1.7 and v2.0 register layouts, global and channel reset, ring publication, completion offsets, halt and resume |
| `drivers/platform/msm/sps/bam.c` | Remote handoff, pipe attribute checks, EE masks, per-pipe thresholds, streaming, lock group, extended addressing |
| `drivers/platform/msm/sps/{sps,sps_bam}.c` | Command flag rules, one empty slot, FIFO writebacks, late interrupt capture |
| `include/linux/{msm-sps.h,dma/qcom_bam_dma.h}` | Descriptor, masked command write and DMA register read formats in `dma::bam` |
| `drivers/crypto/msm/qce50.c` | Command plus data scatter submission and lock release, including the zero-length unlock form |

`regs` describes the generation-specific maps and common fields. `queue`
owns host byte offsets, descriptor DMA and a shadow of every submission.
`irq` captures and acknowledges global and local interrupts. `ctrl`
implements the `dma::bam::Engine` pair.

## Integration and ownership

1. Map the authorized BAM window, acquire power and provide one
   execution environment with dedicated consumer and producer indices.
   Use `Config::local` only with exclusive permission to reset the
   global block. For a firmware-owned BAM use `Config::remote`. On
   enhanced parts with restricted control access, set `Owner::Granted`
   for per-EE enable and grant checks. Serialize changes to shared masks.
2. Select the address size, command policy, thresholds and pipe lock
   groups. Start verifies both descriptor address words when extended
   addressing is available, together with FIFO size, threshold and
   interrupt enables before activating each pipe. A shared EE mask
   update verifies only this pair's bits and preserves other routes.
   Command clients must restrict register access to authorized
   peripheral windows. The low 24 address bits go into the command
   element. Read destinations above 4 GiB require v1.6 or later with an
   extended DMA domain.
3. Supply two `Buffer` values in consumer, producer order. Each has an
   eight-byte aligned coherent FIFO and a distinct mutable descriptor
   slice. For `n` shadow entries, reserve `8 * n` DMA bytes, with
   `2 <= n <= 8191`. There are `n - 1` usable slots. Keep the coherent
   allocations and all payloads mapped until ownership returns.
4. Start the pair. Map and synchronize the command and data buffers.
   Use `dma::bam::scatter` to split large data segments at the
   peripheral's required threshold. Check `free` and submit a batch of
   descriptors to one pipe. Acquire and release command locks in order.
   Each successful batch uses one doorbell after a publication fence.
5. Poll one direction at a time. Interrupt status is also captured by
   polling. For a separate top half, deliver each `IrqHandle::take_irq`
   snapshot to `on_irq` before polling. Each descriptor retires once
   in FIFO order, including command entries. Reclaim and synchronize
   only those payloads whose completions have returned. Producer
   completions may be short, including empty EOTs.
6. `drain` waits for the hardware offset to catch up to the submitted
   tail. The caller still collects completions with `poll`. `pause` and
   `resume` retain ownership and all cursors.
7. Create the IRQ handle after acquiring the pair. It flushes W1C
   before parent EOI. A persistent fault or new work can assert the
   interrupt again. Acknowledge and route the capture to `on_irq`,
   including errors. Recreate the handle on restart. A snapshot from
   an older acquisition, execution environment or pipe pair returns
   `Invalid::Stale` without latching a fault on the new owner.
8. Quiesce the peripheral and IRQ top half before `stop`. A successful
   stop cancels all outstanding descriptors. On a failed transition,
   interrupted start or data-path failure, stop again or acknowledge
   verified isolation and an external reset with `after_reset`. Then
   extract the allocations via `into_buffers`.

## Verification

| Area | Tier | Coverage |
|---|---|---|
| Whole crate | T0 | no_std, forbidden unsafe code, clippy, docs, bare metal and wasm32 |
| FIFO and register arithmetic | T3 / T1 | Five Kani harnesses covering arbitrary valid cursor states, publication, retirement, cursor validation, mapped overlap and register window spacing. Four geometry tests including two properties |
| Control path | T2 | Thirteen tests for layout, handoff, grants, active pipes, cold restart, timeout, cancellation, release and blocked halt |
| Data path | T2 | Ten tests for commands above 4 GiB, both unlock forms, scatter, short EOT, ring wrap, status, late interrupts, backpressure and corrupt DMA |
| Ordering and failure | T2 | One fence, cache and removal test at all 103 local, 97 remote and 96 enhanced-grant MMIO boundaries |
| Future placement | T1 | One Send test |

The model independently reads FIFO descriptors from the simulated bus.
A `qcom_bam_model::Target` supplies peripheral register and stream behavior.
The built-in `Peripheral` supports command readback, masked writes and
packetized data. `qcom_bam_wasm_demo` runs a command list, readback and
stream publication in Wasmtime. With `NopHal` on x86-64 the debug futures
measured 520 bytes for start, 448 for pause and resume, 272 for drain and
544 for stop. Criterion cases compile. No timings recorded.
29 integration tests pass natively.

## SM8850

The OnePlus 15 has two BAMs a host drives, with different register maps:

| Node | Layout | Why |
|---|---|---|
| `bamdma@6C04000`, `qcom,bam-v1.7.0` (SLIMbus) | `Layout::V1_7` | `bam_dma.c` `bam_v1_7_reg_info` |
| the crypto BAM in `qcedev@1de0000` (`0x1dc4000`, `0x22000` bytes) | `Layout::V2_0` | the phone's `qcom,msm-sps-4k` node selects `SPS_BAM_NDP_4K`, whose pipes start at `0xc000` in the 6.12 `sps/bam.c` |

The name `qcom,msm-sps-4k` does not say which map applies: the 4.19 and 5.4
`sps/bam.c` put its pipes at `0x13000` (`Layout::V1_7`). The 6.12 one calls
that map `qcom,msm-sps-v1_7-4k`.

The SLIMbus BAM is `qcom,controlled-remotely` in execution environment 1:
use `Config::remote`. Its descriptor FIFOs are not in RAM but in
`bam_remote_mem` (`0x6c8f000`), 32 descriptors (256 bytes) per pipe, one
after the other in the order the pipes are taken. Pass each as the `Buffer`,
mapped uncached, with a 32-entry shadow.

## Known gaps

No BAM-to-BAM data FIFO, immediate command descriptors, legacy v1.3
layout, MSI routing, secure-world VMID programming or global power
manager. One controller instance owns one pair. External code
coordinates resource ownership among pairs. The platform must ensure
cache coherency for overlapping descriptor cache lines and valid,
nonaliasing payloads, including command destinations. The model uses
synthetic time and peer behavior. No physical execution has been
performed.
