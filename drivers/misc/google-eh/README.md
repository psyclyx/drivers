# halos-google-eh

Google Emerald Hill page compressor and decompressor. Implements the
64-bit registers, type-zero descriptors and DCMD banks described in
[eh_regs.h](https://github.com/LineageOS/android_kernel_google_gs-6.1_google-modules/blob/25a95e4a29816368c4877c42d7c6865a75236164/soc/gs/drivers/soc/google/eh/eh_regs.h) and [eh_main.c](https://github.com/LineageOS/android_kernel_google_gs-6.1_google-modules/blob/25a95e4a29816368c4877c42d7c6865a75236164/soc/gs/drivers/soc/google/eh/eh_main.c).

## Ownership

Supply a page-aligned destination pool, 64-byte aligned descriptor
ring and a staging page per decompression command. Status may live in
the DCMD register or a separate writeback cache line. Start after
enabling clocks, power and DMA translation. Select
`Quirks::IGNORE_GCTRL_RESET` when required by the integration.

`submit` publishes one synchronized source page. Hold it through
completion and retain it on abort. Match results to the returned ticket
in order. A full ring returns `None`. Keep excess pages in a caller
queue. The colored hardware indices wrap at twice the physical depth.
The shared descriptor ring uses one spare entry. Copy the output
before releasing the completion borrow. The split layout uses the
first 3 KiB of each destination page.

`decompress` accepts a pinned natural block or copies an arbitrary
byte slice to a staging page. Keep mapped blocks and destination
pages exclusive until `poll_command` or `wait_command` retires the
command. Use cache maintenance on caller-owned payload mappings
before submission and on destination pages after completion. Control
storage, result words and doorbell ordering belong to the driver.

Normal completions are polled. The error interrupt handle snapshots
the log before acknowledgment. A timeout leaves a live request.
When the engine cannot globally reset, a stuck decompression requires
a platform reset and DMA drain before `after_reset`. Recover buffers
only after stopping the engine or removing its access.

## Verification

T1 tests cover encoding, physical extent checks, selection and cursor
arithmetic. T2 simulates both layouts and completion modes, command
concurrency, wrap, stalls, malformed results, recoverable and fatal
errors. The two fence, cache-sync and removal sweeps cover 78 MMIO
accesses each. T3 checks colored indices, address bounds, markers,
compressed offsets and decompression source geometry. Debug x86-64
control futures use 496 bytes for start, 224 for wait-ready, 272 for
wait-command and 456 for stop. Criterion builds wire-format benchmarks.
The WASI demo round-trips a 4 KiB page.

The controller transports the hardware byte stream unchanged. The
simulator uses an interchangeable run-length codec and test hash.
Its bytes, hashes and timings are unsuitable as silicon test vectors.
Hardware validation remains outstanding.
