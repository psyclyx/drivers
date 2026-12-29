# halos-simplefb

A pure, verified, `no_std` driver for the framebuffer firmware leaves
behind: the `simple-framebuffer` device-tree node or platform data, and the
`screen_info` an EFI stub (GOP) or VESA BIOS fills. It is the hardware
knowledge of Linux `drivers/video/fbdev/simplefb.c`,
`drivers/gpu/drm/sysfb/{simpledrm,efidrm,drm_sysfb_screen_info}.c`,
`drivers/firmware/sysfb_simplefb.c`, `drivers/video/screen_info_{generic,pci}.c`
and the EFI stub's `libstub/gop.c`: which descriptions bind, with what
format, stride and memory range. No registers, no allocation, no `unsafe`.
Drawing is `halos-fb`'s.

Builds for `wasm32-unknown-unknown` and `x86_64-unknown-none`; runs against
the firmware model under `wasmtime`
(`drivers/display/simplefb/model/examples/simplefb_wasm_demo.rs`).

## Scope

| Implemented | Where |
|-------------|-------|
| `struct screen_info`: decode/encode at the uapi offsets, `screen_info_video_type` (including the text-mode classification), `__screen_info_has_lfb`, `__screen_info_lfb_base`/`set_lfb_base` (64-bit capability), `__screen_info_lfb_size` (VESA's 64 KiB units), `__screen_info_lfb_bits_per_pixel`, `screen_info_pixel_format`, efidrm's format table | `wire/screen_info.rs` |
| `EFI_GRAPHICS_OUTPUT_MODE_INFORMATION` decode, `setup_screen_info` (RGB/BGR reserved-8-bit, `PixelBitMask` via `find_bits`, `PixelBltOnly` refused) | `wire/gop.rs` |
| `SIMPLEFB_FORMATS` (all 11 names with their layouts and fourccs) | `wire/formats.rs` |
| `Config::for_platform_data` (`simpledrm_device_create` for platform data / DT: width/height `1..=65535`, stride `≤ INT_MAX` or 0 for the tightest, format by name, `height * stride` within the memory, page-aligned size overflow), `Config::for_screen_info` (`efidrm`/`vesadrm`: video type, format, width/height, base, size, `drm_sysfb_get_stride_si`, visible size); `Controller` (the bound framebuffer: geometry, `PAGE_ALIGN`ed map range, `fb::Surface` over the caller's mapping) | `ctrl.rs` |
| `sysfb_parse_mode`, `sysfb_create_simplefb` (memory resource), `screen_info_fixup_lfb` (which display BAR holds the framebuffer), `screen_info_apply_fixups` (follow a moved BAR, or disable) | `sysfb.rs` |

### Linux files covered

* `include/uapi/linux/screen_info.h`, `include/linux/screen_info.h`,
  `drivers/video/screen_info_generic.c` (`__screen_info_lfb_bits_per_pixel`,
  `screen_info_pixel_format`), `drivers/video/screen_info_pci.c`
  (`__screen_info_relocation_is_valid`, `screen_info_apply_fixups`,
  `screen_info_fixup_lfb`).
* `drivers/firmware/efi/libstub/gop.c`: `find_bits`, `setup_screen_info`.
* `include/linux/platform_data/simplefb.h`: `SIMPLEFB_FORMATS`,
  `struct simplefb_platform_data`.
* `drivers/firmware/sysfb_simplefb.c`: `sysfb_parse_mode`,
  `sysfb_create_simplefb`.
* `drivers/gpu/drm/sysfb/simpledrm.c`: `simplefb_get_validated_format`,
  `simplefb_get_{width,height,stride,format}_{pd,of}`, the size checks of
  `simpledrm_device_create`.
* `drivers/gpu/drm/sysfb/drm_sysfb.c`, `drm_sysfb_screen_info.c`:
  `drm_sysfb_get_validated_int[0]`, `drm_sysfb_get_format`,
  `drm_sysfb_get_{width,height,stride,visible_size}_si`.
* `drivers/gpu/drm/sysfb/efidrm.c`: `efidrm_get_format_si`'s table.
* `drivers/video/fbdev/simplefb.c`: `simplefb_parse_dt`/`simplefb_parse_pd`
  (the same rules, fbdev's side).

## Layout and ownership

```text
src/wire/         screen_info.rs gop.rs formats.rs: pure codecs, usable alone
src/ctrl.rs       Config (two binding paths), Controller, MemRange, PlatformData, page_align
src/sysfb.rs      parse_mode, create_simplefb, find_lfb_bar, relocate
src/error.rs      hw::errors! vocabulary: Invalid, Unsupported (no Wait: nothing is waited on)
src/proofs.rs     Kani harnesses
```

There is no device to own: the caller hands in what firmware said and gets
a validated `Controller` (a geometry and the physical range to map
write-combined). Whoever owns the mapping owns the display. No `async`, no
`Timeouts`, and no `Timeout`/`ControllerGone` errors (nothing has
registers).

`for_platform_data` follows `simpledrm` in accepting a firmware stride
shorter than a line; `Controller::new` then refuses it (a geometry that
would let pixels of one line land in the next).

The model (`drivers/display/simplefb/model`) is firmware: a linear framebuffer
of a configured mode in memory (also a `sim::Device`), described as a
GOP mode, a `screen_info` record (EFI or VESA) and a `simple-framebuffer`
node, each encoded from the specifications independently of the driver;
`scanout()` decodes what the panel shows; faults make the descriptions lie
(zero width, short or overlong stride, too little memory, no base, text
mode) or the display vanish.

## Verification

| Component | Tier | How |
|-----------|------|-----|
| `wire::gop` | T3 | Kani `find_bits_recovers_contiguous_masks`; unit tests for BGR/RGB/bit-mask/BLT-only and the 64-bit base |
| `wire::screen_info` | T1 | unit tests at the uapi offsets (round trip), video types, bits per pixel, formats, VESA size; proptest `random_screen_info_never_misbinds` |
| `ctrl` | T3 | Kani `accepted_screen_info_fits_{512,1024}` (any width, line length, base and memory: an accepted description fits its memory with a stride that holds a line), `page_align_rounds_up`, `contains_is_inclusion`; proptests `random_screen_info_never_misbinds` (random 64-byte records of every video type), `valid_gop_modes_bind` (every efidrm layout, random sizes and padding: exact geometry, DT path agrees) |
| `sysfb` | T3 | Kani `relocation_stays_in_the_bar`; unit tests for parse/create and relocation |
| Binding scenarios | T2 | 6: EFI GOP BGR → `XRGB8888` (GOP-derived and firmware `screen_info` agree), RGB and bit-mask formats with padded strides, VESA 64 KiB units, every `SIMPLEFB_FORMATS` name through the DT path, the sysfb path agrees with efidrm, a 64-bit base; each drawn with `fb` and read back from the panel |
| Fault handling | T2 | 8: zero width, short stride, stride beyond memory, too little memory, no base, text mode and a vanished display, layouts efidrm does not bind (BGR565, indexed, BLT-only), unknown format name and a short mapping |
| Audits (`tests/audit.rs`) | T2 | 2: binding (both paths) and drawing a frame leave the trace empty, so the fence and sync audits and the removal sweep are vacuous (no registers, no DMA: the crate takes no `Mmio` or `DmaBuffer`); the sweep's one index, a display gone before bind, binds the same controller from what firmware left and still makes no access. The empty-trace assertion forces a real audit if the driver ever touches the device |
| Whole stack | T2+ | `simplefb_wasm_demo` under `wasmtime` |

Counts: 12 unit tests, 18 scenario/property/audit tests; `scripts/kani.sh -p
halos-simplefb` runs 6 harnesses, the slowest 0.7 s. `size / height` with a
symbolic height runs past the gate's budget in Kani, so the binding harness
fixes the height (a power of two) and the proptests cover all heights.

## Performance

`cargo bench -p halos-simplefb` (criterion, x86_64, release; measured before
cohesion pass 4 and not re-run since). There is no
register path; the costs are binding once and the damage copy per frame.

| Benchmark | Time | Throughput |
|-----------|------|------------|
| `bind_screen_info`: decode 64 bytes, validate, build the controller | 17 ns | |
| 1080p damage copy from an `XRGB8888` shadow, native `XRGB8888` | 161 µs | 48 GiB/s |
| 1080p damage copy converting to `RGB565` | 386 µs | 20 GiB/s |

## Integrating

```text
si   = ScreenInfo::read(&boot_params.screen_info)        // or GopMode::read(&info, base, size).screen_info()?
cfg  = Config::for_screen_info(&si)?                     // or Config::for_platform_data(&pd, reg)?
fb   = Controller::new(cfg)?
map  = map_write_combined(fb.map_range())                // the caller's
surf = fb.surface(map)?                                  // fb: fill, glyphs, damage copy
on PCI reassignment: sysfb::relocate(&mut si, &sysfb::find_lfb_bar(&si, &bars)?, new_bar)
```

No QEMU scenario: QEMU's aarch64 `virt` and q35 boot without UEFI here
(`-kernel`), so no firmware framebuffer is handed over. A `ramfb` or OVMF
GOP scenario would exercise it on real firmware.

## Known gaps

* Indexed modes (`C8`, VESA palettes: `vesadrm`'s palette programming
  through VGA DAC or the VBE PM interface) are refused.
* `simplefb`'s clocks, regulators, power domains and the `memory-region`
  vs `reg` preference are the caller's (device-tree plumbing).
* `ofdrm`, `corebootdrm`, `efifb`/`vesafb` quirks (`efifb_dmi_list`, the
  Apple `screen_info` fix-ups, `VIDEO_CAPABILITY_SKIP_QUIRKS` handling) are
  not ported.
* Panel physical size and orientation (DT `panel` phandle, DMI quirks) are
  not decoded.
