# halos-blit

Common image-plane validation and DMA ownership for asynchronous
memory-to-memory image engines. The interface follows the reader and
writer exclusion rules described in Linux `include/linux/dma-resv.h`.
All state is caller-owned and fixed-capacity. Fences for external
producers and scheduling policy stay with the embedding.

## Integration

Construct a `Pool<D, N, S>` with one to 64 disjoint mappings and one
to 64 hardware slots. Check any command memory with `check_disjoint`.
Provide the engine's inclusive address limit. Give clients access to
idle storage through `Engine::buffers`. Each mapping must have independent
backing and cache lines. `Pool::for_stream` additionally permits zero
mappings for live FIFO jobs. These reserve slots and use ordinary
controller-scoped tickets. Every DMA binding to an empty pool fails.

Use `Image<F>` with an engine format, full dimensions, a half-open
`fb::Rect` and buffer-relative `Storage`. The driver checks hardware
limits and sampling with `Image::check`. A `Layout` describes up to
four DMA lanes. Its packed offsets may place metadata before samples
even if the corresponding register indices are higher. A split image
uses independently mapped locations for its active planes.

1. Find a free hardware slot. Begin a `Plan` and call `image` for
   every input and destination. Use `bind` for separate control data.
   Any rejected binding leaves the rest of the plan unchanged. Dropping
   a plan discards the entire submission.
2. After command validation, call `publish`. This transfers ownership
   to the device and returns the `Ticket` to correlate with completion.
   Issue the hardware command after publication. A CPU write or read
   cannot touch an active DMA buffer. Concurrent jobs can share input
   mappings. Writeback claims a whole mapping exclusively.
3. Confirm hardware completion before calling `complete`. Cache
   ownership returns after the final reader. On reset first quiesce
   the device, then call `reset`. Slot reuse and reset preserve the
   generation sequence. Scope tickets to the originating controller.

## Protected images

`Pool` accepts `hw::dma::memory::Protected` leases and mixed
`Allocation` storage. Use `Plan::layer` to bind an image and obtain
its protection flag for the hardware. Every active plane must have
the same protection. Ordinary `image` and `bind` requests reject
protected buffers. The driver must enforce source and target policy
and enable hardware protection before submitting a protected job.

CPU staging through a generic engine requires
`E::Buffer: hw::dma::memory::Mappable`. A mixed pool also checks
each allocation before access. The allocator owns coherence for
protected allocations. All images share the same barrier, leasing and
quiescence rules.

For single-slot hardware flow control, the consumer can lend a range
of its active read mapping through `Pool::input_view`. The lending
driver must bind the exact range and prevent CPU access. Stop the
upstream writer before dropping the borrow and retiring the input.
The ticket and range checks reject stale jobs, output mappings and
out-of-bounds requests. The two devices must see compatible addresses
and cache attributes.

## Device models

`blit-model` tracks simulated DMA mappings and validates active row
spans, including the last row of a cropped image. `Raster` converts
packed RGB, interleaved pairs, three-plane 4:2:2 and 4:2:0, and semiplanar YUV to normalized
16-bit samples. Four samples can share five bytes in packed ten-bit planes.
`Format::HighDepth` also handles partial final groups and 12-bit rows,
with tight bit packing or high or low alignment in 16-bit words.
The first pixel in a subsampling group supplies shared
chroma. Models decode their own register fields and handle tiled and
compressed layouts separately.

## Verification

Twenty-four tests include generated layouts and randomized out-of-order job
schedules against an independent table, packed-word round trips
and every 10- and 12-bit code in tight and word modes, plus split
8+2 semiplanar storage and protected ownership. Nine Kani harnesses cover live FIFO tickets, input loans,
addresses, crops, aligned packing, aliasing, conflicting accesses and
shared readers and uniform protection. Device-specific code owns command formatting, pixel
semantics, IRQ handling and proof of quiescence.

## Limits

No in-place processing or implicit waiting for other producers.
Suballocation is supported for planes of one image. Concurrent
writeback to disjoint regions of one allocation still requires
different mappings. The pool checks device-visible intervals and
relies on the embedding to exclude physical aliases.
