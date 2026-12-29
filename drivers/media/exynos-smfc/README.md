# halos-exynos-smfc

Samsung standalone baseline JPEG encoder and decoder. The host programs
the image and entropy engines directly. No firmware is required.

## Scope and Linux references

The reference is `soc/gs/drivers/media/platform/exynos/smfc` in the
supplied Google kernel modules, revision `25a95e4`.

| Reference | Implementation |
| --- | --- |
| `smfc-dev.c` and `smfc.h` | Capability rows, completion, dual-codec and camera ownership, watchdog |
| `smfc-regs.h` and `smfc-regs.c` | Reset, plane offsets, burst lengths, table SRAM, start and IRQ protocol |
| `smfc-v4l2-ioctls.c` | 19 memory packings, aligned crop, plane padding, compression settings |
| `smfc-stream-parser.c` | Baseline JPEG parsing via `halos-jpeg`, plus marker, table and optional coefficient validation |

| Variant | Encode | Decode | Secondary JPEG | Camera flow control | Decode burst |
| --- | --- | --- | --- | --- | --- |
| Exynos3475 | Yes | — | — | — | — |
| Exynos7420 | Yes | Yes | — | — | 32 bytes |
| Exynos7870 | Yes | Yes | Yes | — | 16 bytes |
| Exynos8890 | Yes | Yes | Yes | Yes | 16 bytes |

## Layout and ownership

`image` covers gray, RGB/BGR 565 and 24-bit, BGRA/RGBA, four packed
4:2:2 orders, NV12/21/16/61 and planar YUV420, YVU420, YUV422 and
YUV444. Each plane has a byte offset and stride. Initial and row skip
registers account for both crop and padding. Dimensions are 8 through
16368 with whole chroma groups. `wire` validates both 32-bit IOVA
arenas, selectors, tables and complete decoder bursts. `ctrl`, `io` and
`irq` implement one serialized engine over the `regs` map.

The controller owns both DMA arenas. Input and output must be disjoint,
including padding. A job leases both through completion and release.
A completion reports each JPEG segment or the decoded image layout.
Keep the platform mappings live until stop or external quiescence.

## Integrating

1. Select a `Variant`, power the block and enable its clock gates and
   bandwidth votes. Supply an MMIO view and two DMA buffers to
   `Controller::new`. Call `start` to probe and release reset.
2. For memory compression, fill the input with `write_input`. Use
   `Image::packed` for contiguous planes or provide explicit planes.
   Select `Encode`, optional `Thumbnail` and custom quantizers or
   quality percentages. Allocate at least `capacity` for each stream.
   A secondary JPEG consumes a separate source image. Both share the
   raw format. The main image may be cropped.
3. For hardware flow control, call `prepare_camera` before arming a
   synchronized upstream producer. Choose matching packed 4:2:2 or
   two-plane 4:2:0 input and sampling. Set `Encode::camera` and arm
   the codec before the camera starts. A producer sharing the same
   device address space can borrow `camera_input(job)` and use it as its
   writeback DMA buffer. The producer owns the handshake. Quiesce it
   before returning the view or attempting release or abort. An IRQ
   handle can still capture a pending completion during the borrow.
4. For decoding, stage the JPEG in the input arena and supply its
   exact payload range, an output image and `jpeg::Tables` scratch.
   The complete leading and trailing DMA bursts must be mapped. The
   default validation checks the header and marker structure. Enable
   `verify_coefficients` for a complete software scan before dispatch.
5. Use `submit_encode` or `submit_decode` followed by `poll`, `wait`
   or serialized IRQ work. `encode` and `decode` combine submission
   with a bounded wait. Interrupt callers mask and capture using
   `IrqHandle::take_irq`, then deliver each snapshot once to `on_irq`.
   Drain IRQ work before switching to polling or resetting.
6. Read the completed output with `read_output`, then `release` the
   lease. A timeout retains the live request. Wait again or recover
   after upstream quiescence. Synchronize interrupts and call `stop`
   before gating clocks. On removal, revoke DMA before `into_buffers`.

The launch path performs cache maintenance and the DMA write barrier.
The completion owner checks status and lengths before a DMA read
barrier and CPU synchronization. A fault preserves the mapping lease
for recovery. Software reset clears restart and secondary state on
every submission.

## Model and verification

The model decodes register words independently, maps exact DMA ranges
and performs an integer 8×8 DCT or inverse DCT. It supports chroma
downsampling, edge replication, YCbCr conversion, all raw plane
packings, two compressed streams and an explicit camera handshake.
Both directions use the baseline entropy codec in `halos-jpeg`.
Synthetic failures exercise missing secondary completion, bad stream
sizes, DMA revocation, stuck reset, stalling and removal.

| Component | Tier | Evidence |
| --- | --- | --- |
| Pixel geometry, tables and stream DMA | T3 | Eight layout tests, including three properties, and six Kani harnesses for ranges, a padded scan line, selectors, capacity, formats and bursts |
| Engine and DMA | T3 | Eleven model tests, including both directions for all 19 packings, camera synchronization, dual compression, sparse Huffman tables and fault recovery |
| Ordering and hot removal | T3 | Trace audits for fences and cache synchronization, plus a sweep across 356 register accesses in a real encode and decode |
| Control futures | T3 | Send and size checks over `ZeroMmio`, `NopHal` and `HostDma` |

On x86-64 the measured futures were 328 bytes for `wait`, 552 for
`encode` and 488 for `decode`. Reset, submission and IRQ work are
synchronous. The WASI example `exynos_smfc_wasm_demo` round-trips
a grayscale image. Criterion cases cover plane preparation, dispatch
and IRQ capture. No benchmark numbers are available.

## Known gaps

No silicon measurements. The model uses an ideal Q14 transform,
full-range integer color conversion, block-averaged decimation and
nearest chroma expansion. Silicon rounding and filtering may differ.
The camera handshake models frame readiness. It has no line-level
producer or physical interconnect timing.

The decoder requires matching output dimensions and conventional
component labels. For color it uses shared chroma quantization and
DC0/AC0 for luma because the reference decoder packs overlapping
selector fields. Restart intervals above 255 are rejected on decode.
The encoder limit is 64. Only baseline single-scan streams are
supported. Exynos7420 decompression cropping and downscaling are
outside the implemented register sequence.

The output register reports length after compression. The driver
requires a conservative worst-case scan bound plus header and burst
space before launch. This may exclude large jobs from the 32-bit
aperture. Use an isolated DMA domain. Power, platform IRQ routing,
clock gates, rate votes and camera synchronization remain external.
