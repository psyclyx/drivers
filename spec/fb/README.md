# halos-fb

Pure, verified, `no_std` framebuffer primitives every simple display driver
shares: DRM format codes and format info, the Linux pixel conversions, clip
rectangles and damage, the fbdev drawing hooks (fill, copy, 1-bit image
expand), the DRM shadow-plane damage copy with format conversion, and EDID
decoding. It is what `drivers/gpu/drm/drm_fourcc.c`, `drm_format_helper.c`,
`drm_format_internal.h`, `drm_rect.c`, `drm_edid.c` and
`drivers/video/fbdev/core/{cfbfillrect,cfbcopyarea,cfbimgblt}.c` know,
without a `drm_device`, an `fb_info` or an allocator. No state, no
allocation, no `unsafe`, no dependency beyond `halos-hw`.

It is not a driver (no registers, no lifecycle), like `halos-scsi`: display
drivers depend on it. Today those are `halos-bochs` and `halos-simplefb`.
Builds for `wasm32-unknown-unknown` and `x86_64-unknown-none`; drawn into
QEMU VRAM by the `bochs_display` (aarch64) and `bochs_vga_ports` (x86)
scenarios, where the aarch64 frame's checksum matches a QEMU `screendump`
(`scripts/qemu-screendump.sh`).

## Scope

| Implemented | Where |
|-------------|-------|
| `DRM_FORMAT_*` codes (`fourcc_code()`, `DRM_FORMAT_BIG_ENDIAN`, `%p4cc` display) | `fourcc.rs` |
| `Format`: 24 byte-sized single-plane formats (`C8 R8 RGB332 RGB565 BGR565 XRGB1555 ARGB1555 RGBX5551 RGBA5551 ARGB4444 RGB888 BGR888 {X,A}{RGB,BGR}8888 {RGB,BGR}{X,A}8888 {X,A}{RGB,BGR}2101010`) with `__drm_format_info()`'s `cpp`, `depth`, `has_alpha`, `is_color_indexed`, the channel layout of `struct pixel_format`, `drm_format_info_min_pitch`, lookup by fourcc and by layout (`drm_sysfb_get_format`) | `format.rs` |
| Every `drm_pixel_xrgb8888_to_*` and `drm_pixel_argb8888_to_argb4444`, bit for bit; the generic pack/unpack model they are proved against | `pixel.rs` |
| `struct drm_rect`: intersect, translate, union, contains, `drm_atomic_helper_damage_merged` | `rect.rs` |
| `Geometry` (width, height, stride, format; validated once so every pixel offset is in bounds), `Surface`/`SurfaceRef` over the caller's bytes, `drm_fb_clip_offset` | `surface.rs` |
| `cfb_fillrect` (`ROP_COPY`, `ROP_XOR`), `cfb_copyarea` (overlap-safe), `cfb_imageblit` for 1-bit images (fg/bg), `drm_fb_memcpy`, `drm_fb_xrgb8888_to_*` (damage blit with conversion), `drm_fb_swab`; all clipped | `draw.rs` |
| EDID base block: `drm_edid_header_is_valid` score, block checksum, PNP id, product, serial, date, size, extension count, established timings, descriptors (`drm_mode_detailed` → `Mode` with Linux's sync fix-ups and rejections, monitor name/serial/string, range limits), standard timings (`drm_mode_std` size rule), `drm_mode_vrefresh`, `Mode::valid_raster` checks active and sync intervals | `edid.rs` |

### Linux files covered

* `include/uapi/drm/drm_fourcc.h`; `drivers/gpu/drm/drm_fourcc.c`:
  `__drm_format_info` (the rows of the formats above), `drm_format_info_min_pitch`.
* `drivers/gpu/drm/drm_format_internal.h`: every `drm_pixel_*` helper.
* `drivers/gpu/drm/drm_format_helper.c`: `drm_fb_clip_offset`,
  `drm_fb_xfrm` line loop, `drm_fb_memcpy`, `drm_fb_swab`, every
  `drm_fb_xrgb8888_to_*` and `drm_fb_argb8888_to_argb4444`.
* `include/video/pixel_format.h` (`pixel_format_equal`),
  `drivers/gpu/drm/sysfb/drm_sysfb.c` (`drm_sysfb_get_format`).
* `drivers/gpu/drm/drm_rect.c`, `include/drm/drm_rect.h`,
  `drm_damage_helper.c` (`drm_atomic_helper_damage_merged`).
* `drivers/video/fbdev/core/{cfbfillrect,cfbcopyarea,cfbimgblt}.c` over
  `fb_fillrect.h`, `fb_copyarea.h`, `fb_imageblit.h`: the semantics for
  byte-sized pixels (`ROP_COPY`/`ROP_XOR`, MSB-first bitmaps, overlapping
  copies).
* `drivers/gpu/drm/drm_edid.c`: `drm_edid_header_is_valid`,
  `drm_edid_block_checksum`, `drm_mode_detailed`, `drm_mode_std`,
  `drm_edid_get_monitor_name`; `drm_modes.c` `drm_mode_vrefresh`.

## Layout and ownership

```text
src/fourcc.rs   Fourcc and the DRM_FORMAT_* constants
src/format.rs   Format, FormatInfo, Channel
src/pixel.rs    Linux's pixel conversions, Rgb pack/unpack
src/rect.rs     Rect, merge_damage
src/surface.rs  Geometry, Surface, SurfaceRef
src/draw.rs     fill, clear, copy_area, blit_mono, blit, blit_damage, blit_swab
src/edid.rs     Edid over any ByteSource, Mode, descriptors, standard timings
src/error.rs    Error { Invalid, Unsupported }
src/proofs.rs   Kani harnesses
```

Nothing is held between calls. A `Surface` borrows the caller's bytes for a
draw; whoever owns the mapping decides who draws when. Framebuffer memory
needs no fences (the display scans it asynchronously; Linux issues none
around `drm_fb_memcpy`). Every operation clips first and returns the
destination rectangle it touched, so a caller can turn it into damage.

## Verification

| Component | Tier | How |
|-----------|------|-----|
| `pixel` conversions | T3 | Kani `linux_conversions_match_model` (every input word, every destination Linux converts to: channel bits equal the generic model, value fits the pixel), `xrgb2101010_replicates`, `pack_unpack_roundtrip_{565,332,2101010,8888}`; proptests `conversions_match_channel_model`, `eight_bit_formats_roundtrip`; unit tests of Linux's values |
| `format` | T3 | Kani `min_pitch_exact`; unit tests: table in enum order, channels inside the pixel and disjoint, fourcc round trip, `drm_fourcc.h` values, efidrm's layouts resolve |
| `rect` | T3 | Kani `rect_intersect_is_set_intersection`, `rect_union_contains_both` (all `i32`); proptest `rect_algebra`; saturation unit tests |
| `surface::Geometry` | T3 | Kani `geometry_offsets_{xrgb8888_1080p,rgb888_4k,rgb565_2k}_stride` (any width, height and pixel: bytes in bounds, `size == height * stride`); proptest `geometry_offsets_in_bounds` over every `u32` width/height/stride and format |
| `draw` | T1 | proptests against a per-pixel model on random geometries (every format, padded strides, rectangles off every edge, random backing bytes so padding is checked untouched): `fill_matches_model` (copy and XOR), `copy_area_matches_model` (overlaps in all directions), `blit_mono_matches_model`, `blit_converts_like_linux` (every destination, unsupported ones rejected), `same_format_blit_is_memcpy`; unit tests |
| `edid` | T3 | Kani `detailed_timing_is_ordered` (every accepted descriptor has a valid raster and no overflow), `standard_timing_bounds`; proptests `detailed_timing_roundtrip` (against an encoder), `any_block_decodes_without_panicking`; a QEMU-shaped sample block |
| Whole stack | T2+ | drawn into QEMU VRAM (aarch64 `bochs-display`, x86 `VGA`) and read back; the aarch64 frame's FNV-1a equals the QEMU `screendump`'s |

Counts: 20 unit tests, 11 property tests; `scripts/kani.sh -p halos-fb` runs
14 harnesses, the slowest 1.7 s. A symbolic stride (or an odd constant one)
makes the geometry harness's 64-bit products run past the gate's 3-minute
budget, so the Kani harnesses fix the stride and the proptest covers all
strides.

## Performance

`cargo bench -p halos-fb` (criterion, x86_64, release, an 8 MiB 1080p
buffer that stays in the host's last-level cache; against VRAM the bound is
the bus). Each against the per-pixel loop a driver would otherwise write
(`pixel`/`put_pixel` per pixel, bounds-checked, format dispatched per
pixel; measured before cohesion pass 4 and not re-run since):

| Benchmark | Time | Throughput | Naive per-pixel | Speed-up |
|-----------|------|------------|-----------------|----------|
| fill 1080p `XRGB8888` | 123 µs | 63 GiB/s | 5.29 ms | 43x |
| fill 1080p `RGB888` | 95 µs | 61 GiB/s | 6.44 ms | 67x |
| fill 1080p `RGB565` | 61 µs | 63 GiB/s | 4.96 ms | 81x |
| XOR fill 1080p `XRGB8888` | 118 µs | 66 GiB/s | | |
| scroll 1080p up one 16-line row (`copy_area`) | 127 µs | 61 GiB/s | | |
| damage blit 1080p, same format (`drm_fb_memcpy`) | 198 µs | 39 GiB/s | | |
| damage blit 1080p `XRGB8888` → `RGB565` | 407 µs | 19 GiB/s | 11.2 ms | 28x |
| damage blit 1080p `XRGB8888` → `BGRX8888` | 390 µs | 20 GiB/s | 10.8 ms | 28x |
| damage blit 1080p `XRGB8888` → `RGB888` | 601 µs | 13 GiB/s | 10.3 ms | 17x |
| 240 8x16 glyphs (a text row), `XRGB8888` | 25.3 µs | 4.5 GiB/s | 79.5 µs | 3.1x |

A fill copies a 96-byte pattern block (a whole number of pixels for 1–4
bytes per pixel) along each line; a copy is one `memmove` per line; a
conversion is a monomorphic loop per destination format (the pixel
function inlines and vectorises). Glyphs are per-row work on 32-byte rows,
so per-row overhead, not bandwidth, bounds them.

## Integrating

```text
g   = Geometry::new(w, h, stride, Format::Xrgb8888)?   // from the driver: bochs scanout_geometry, simplefb geometry
fb  = Surface::new(mapped_vram, g)?
fb.fill(Rect::new(x, y, w, h), Rgb::new(r, g, b).pack(g.format())?, Rop::Copy)
fb.blit_mono(x, y, &MonoImage { width: 8, height: 16, data: glyph }, fg, bg)?
fb.copy_area(Rect::new(0, 16, w, h - 16), 0, 0)        // scroll
fb.blit_damage(&shadow.as_ref(), merge_damage(&clips, &g.bounds())?)?
edid = Edid::new(&bytes[..])?; edid.preferred_mode()
```

`halos-virtio`'s GPU could use this crate (not done; that crate is another
author's): `Format` for `virtio_gpu_translate_format`'s fourcc ↔
`VIRTIO_GPU_FORMAT_*` table, `edid::Edid` over the `GET_EDID` response
(`DmaBytes` is a `ByteSource`), `merge_damage` for the `RESOURCE_FLUSH`
rectangle, and `blit_damage` to fill guest backing from a shadow buffer.

## Known gaps

* Sub-byte formats (`C1/C2/C4`, `R1/R2/R4`, the 1/2/4 bpp fbdev modes and
  `FB_PIXMAP` bit-reversed layouts), multi-planar and YUV formats, 16-bit
  per channel and floating-point formats are not implemented.
* `drm_fb_xrgb8888_to_mono`/`_gray2` (the dithering to 1 and 2 bits) and the
  big-endian `DRM_FORMAT_*` rows (only `drm_fb_swab` is offered) are not
  ported.
* Colour-image blits (`fb_image` with `depth > 1` through a pseudo-palette)
  are not implemented; 1-bit images and same-format/converting blits are.
* fbdev's palette (`fb_cmap`, `pseudo_palette`) is the caller's: raw pixel
  values go in.
* EDID: only the base block is decoded. CTA-861 and DisplayID extensions,
  the established-timings table to modes, `drm_mode_std`'s special cases
  (1360/1366 x 768) and the EDID quirk table are not ported.
