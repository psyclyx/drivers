# Qualcomm QDSS control and status registers

The main CSR controls external STM hardware events, the BAM bridge,
periodic USB flush and the trace byte counter. A second layout exposes
an always-on timestamp latch. A normal CSR can also have the latch.
Supply the features advertised for each mapping. The caller selects
the event encodings, holds the route's clocks and regulators and sets
up the downstream sink, interrupt and USB resources.

The register layout, rising-edge capture and flush order follow
[coresight-csr.c](https://github.com/LineageOS/android_kernel_oneplus_sm4350/blob/98a38783f42f5588bf00cd933e299aedc589bc10/drivers/hwtracing/coresight/coresight-csr.c).
[coresight-hwevent.c](https://github.com/LineageOS/android_kernel_oneplus_sm4350/blob/98a38783f42f5588bf00cd933e299aedc589bc10/drivers/hwtracing/coresight/coresight-hwevent.c)
supplies the event path. Index only the four documented local words.
[coresight-byte-cntr.c](https://github.com/LineageOS/android_kernel_oneplus_sm4350/blob/98a38783f42f5588bf00cd933e299aedc589bc10/drivers/hwtracing/coresight/coresight-byte-cntr.c)
arms the counter in units of eight bytes. The host forwards the number of
edges since the last service. No CSR interrupt status needs clearing. The driver rejects busy outputs, quiesces owned routes
for suspend and restores the previous values of touched event banks.
An interrupted programming sequence can be unwound by retrying stop.

## SM8850

Both CSR nodes have the known layouts. The main one also selects the trace IDs
each trace router accepts. Use `admit` before a source with that ID starts.
`Router` has the two offsets of the board (`csr-atid-offset`). `connect`
serves the byte counter of the first router. The one of the modem's router
(`csr-irqctrl-offset` 0x70), the single flush bit and the heartbeat of
newer chips are left out. The reference is
`drivers/hwtracing/coresight/coresight-csr.c` in the
[SM8850 kernel](https://github.com/OnePlusOSS/android_kernel_oneplus_sm8850).

## USB delivery

Use `usb` for the BAM bridge with an externally supplied DMA pipe. For
software delivery, configure [the USB function](src/function.rs) on a
normal bulk IN endpoint. These descriptors follow
[f_qdss.c](https://github.com/LineageOS/android_kernel_oneplus_sm4350/blob/98a38783f42f5588bf00cd933e299aedc589bc10/drivers/usb/gadget/function/f_qdss.c)
for the software channel selected in
[coresight-tmc-etr.c](https://github.com/LineageOS/android_kernel_oneplus_sm4350/blob/98a38783f42f5588bf00cd933e299aedc589bc10/drivers/hwtracing/coresight/coresight-tmc-etr.c).
The composite gadget owns enumeration, the optional control interface
and USB request lifetimes.

Start the ETR with sources quiet. Call `connect` with the current ETR
position. Linux uses 64 KiB periods, a five-second idle timer and up to
255 outstanding requests. Feed accumulated edges to `Reader::on_irq`.
Use `Wake::Ready` to drain complete blocks and `Wake::Timeout` with a
fresh write position for partial blocks. Copy each packet into a free
USB request and call `commit` once the endpoint accepts it. Dropping a
packet leaves it pending. Reserve one period for the active writer.
The returned overrun count excludes bytes already sent. Take care to
count every edge, limit service latency during the copy and use coherent
memory for unaligned partial transfers. Before suspend, quiesce the
source, synchronize interrupts and disconnect. Complete or cancel any
remaining USB requests before releasing their buffers.

### Period boundaries

The Linux worker sizes a scatterlist from the remaining byte count
rounded up to pages, then requests a full page per entry. The first
entry can start partway into a page. With a non-page-aligned initial
write pointer the final entry can end before or after the counter
boundary. The reader here uses the remaining bytes in the period
and leaves page splitting to the sink. The [regression test](tests/stream.rs)
covers both directions. A comparison with the compiled worker arithmetic
and `tmc_sg_table_get_data` on a 4 MiB ring matched 1,048,576 partial
lengths. For the next full block the C code returned the expected
aggregate in 4,096 page-aligned cases, too few bytes in 522,240 cases
and too many in 522,240 cases. The Rust reader stopped at the period
boundary in all cases.

## Checks

Twenty tests include T1 threshold, packet, overrun and descriptor
properties. T2 covers timestamp rollover, paired STM events, boot
ownership, failed teardown, USB write order, power loss and removal at
188 main and 32 always-on accesses. The [DWC3 integration](tests/usb.rs)
checks staged bulk transfers from a live ETR as it wraps and overwrites
the source pages. The CSR model generates edges from injected trace bytes.
The tests also passed under Miri.
Seven T3 Kani proofs cover count alignment, trace ID bits, layout conflicts, output
fields, ring overrun, partial transfers and USB descriptors. There is
no physical BAM or USB test here. A comparison across all four blocks
and all 65,536 periods matched 1,048,576 USB control and flush words
from the compiled LineageOS routines. The WASI demo counts three edges
across two deliveries. No control futures. Benchmarks compile only.
