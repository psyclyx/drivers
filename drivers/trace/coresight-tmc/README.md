# halos-coresight-tmc

Arm Trace Memory Controller for ETB and ETF SRAM capture, ETF hardware
FIFO forwarding and ETR external DMA. Register sequences follow
[LineageOS TMC-ETF](https://github.com/LineageOS/android_kernel_oneplus_sm4350/blob/98a38783f42f5588bf00cd933e299aedc589bc10/drivers/hwtracing/coresight/coresight-tmc-etf.c),
[TMC-ETR](https://github.com/LineageOS/android_kernel_oneplus_sm4350/blob/98a38783f42f5588bf00cd933e299aedc589bc10/drivers/hwtracing/coresight/coresight-tmc-etr.c), [Android TMC](https://android.googlesource.com/kernel/common/+/refs/tags/android14-6.1-2026-03_r26/drivers/hwtracing/coresight/coresight-tmc-core.c)
and the [Exynos ETM path](https://github.com/LineageOS/android_kernel_google_gs-6.1_google-modules/blob/25a95e4a29816368c4877c42d7c6865a75236164/soc/gs/drivers/soc/google/debug/exynos-coresight-etm-zuma.c). Device IDs include the
[SoC-600 TMC variants](https://github.com/pyocd/pyOCD/blob/main/pyocd/coresight/component_ids.py).

## Integration

Supply an authorized, powered register page. `identify` checks the
AMBA identity, memory interface and ETR authorization. `Config`
accepts firmware-provided peripheral IDs. Use `Config::FIFO` for a
hardware link or `Config::CIRCULAR` for a sink. Use `Config::QDSS` for a
circular sink that stops on CTI-driven FLUSHIN. The two Zuma presets
select the Exynos formatter and AXI settings for a fresh flat ETR
session or ETF link. Use `Config::BDU` and `Config::BDU_FIFO` for
the dedicated Exynos bus debug path. The FIFO uses a 256-word
watermark. The flat ETR uses a zero trigger count and no formatter.
Clock gates, trigger wiring, trace sources,
power isolation and USB endpoint ownership belong to the host.

For a device aperture such as an ETR MIU, use `Controller::peer`
with an authorized bus segment. Start the consumer before enabling
trace sources. A peer destination has no CPU mapping or snapshot,
so the host never clears or reads it. Keep it pinned through `stop`.

Provide exclusive memory for external capture. A flat ring must align
to the larger of a formatter frame and a memory beat. For an integration
that supports native SG, pass logical data pages and one contiguous
table sized with `wire::table_size`. The TMC granule is 4 KiB. Data
and table pages must not overlap. Descriptors address 40 bits even on
an ETR with a wider flat address range.

Start the sink, start links downstream first and then start the sources.
Stop the sources first. Flush link FIFOs with `stop`. Use `freeze` to
complete pending writes before a read. `drain` copies whole words in
chronological order. The on-chip read port uses an all-ones sentinel.
An ETR capture preserves all word values. On wrap, `Capture::lost` lets
the consumer insert `wire::BARRIER` for a Linux-compatible decoder.
Calling `stop` directly discards the capture. Retain all DMA mappings
through successful stop or external isolation, including after a timeout
or cancellation. `into_buffers` returns the controller on a premature
request.

For a running ETR, [position and read_live](src/ctrl.rs) translate a
producer address and copy a bounded range of completed words. Use the
same pinned ring for a whole session. A reader must keep up with wrap,
account for counter edges and use coherent DMA or own whole cache lines.
The driver samples both halves of the pointer and asks the caller to
retry if the high word changes. See [software USB capture](../qcom-qdss/tests/usb.rs)
for a reader over noncontiguous pages.

## Checks

Twenty-six model tests include T1 descriptor and ring properties, T2 DMA
across 4 GiB, reversed pages, 1,024 and 1,025 data pages, wrap, pending
flush cancellation, timeouts, external flushes, busy devices, failed access and memory
errors. Removal audits check 82 ETB, 67 FIFO, 108 flat, 77 peer and 108 SG register
accesses. The tests also passed under Miri. The [Android table builder](https://android.googlesource.com/kernel/common/+/refs/tags/android14-6.1-2026-03_r26/drivers/hwtracing/coresight/coresight-tmc-etr.c)
compiled for 4 KiB pages matched all 8,396,806 descriptor words for
1 through 4,096 data pages. Five T3 Kani harnesses cover descriptors,
table capacity, ring bounds, peer aperture bounds and AXI fields. The WASI example drains a
wrapped ETR. Native control futures are Send and measure 512 bytes for
start, 496 for freeze and 536 for stop. The benchmark builds without
running. No physical trace hardware was exercised.
