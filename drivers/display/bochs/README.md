# halos-bochs

A pure, verified, `no_std` driver for the Bochs/QEMU DISPI display
interface: QEMU's `-vga std` (`VGA`), `secondary-vga` and `bochs-display`,
real Bochs, Simics. It is the hardware knowledge of Linux
`drivers/gpu/drm/tiny/bochs.c` without DRM: no planes, CRTCs, connectors,
GEM objects, atomic state, fbdev emulation or vblank timer. No allocation,
no locks, no atomics, no `unsafe`, no DMA. Pixels are `halos-fb`'s.

Builds for `wasm32-unknown-unknown` and `x86_64-unknown-none`; runs against
the model under `wasmtime`
(`drivers/display/bochs/model/examples/bochs_wasm_demo.rs`), on QEMU aarch64
`virt` with `-device bochs-display` over the MMIO BAR (`boot-qemu`
scenario `bochs_display`, whose frame checksum `scripts/qemu-screendump.sh`
matches against a QEMU `screendump`), and on QEMU q35 with `-device VGA`
over the legacy I/O ports (`boot-qemu-x86` scenario `bochs_vga_ports`).

## Scope

| Implemented | Where |
|-------------|-------|
| `VBE_DISPI_INDEX_*`, `VBE_DISPI_ID*`, the `ENABLE` bits (`ENABLED`, `GETCAPS`, `8BIT_DAC`, `LFB_ENABLED`, `NOCLEARMEM`), the MMIO BAR layout (EDID at 0, VGA ports at `0x400`, DISPI at `0x500`, QEMU extensions at `0x600`), the VGA ports blanking uses | `regs.rs` |
| `Transport`: `MmioTransport` (BAR2) and `PortTransport` (`outw` index to `0x1ce`, data at `0x1cf`, VGA ports) behind one `Controller<X: Transport>` (`bochs_dispi_read/write`, `bochs_vga_readb/writeb`, `bochs_uses_mmio`) | `transport.rs` |
| `bochs_mode_config_mode_valid` (plus `mode_config.max_*` and the device's 8-pixel width granularity), the `bochs_hw_setmode` layout (32 bpp, stride, virtual height), the `bochs_hw_setbase` arithmetic (`VIRT_WIDTH`, `X_OFFSET`, `Y_OFFSET`), page offsets | `mode.rs` |
| `bochs_pci_tbl[]` and `enum bochs_types` (`board_for`) | `quirks.rs` |
| `Config::for_pci` (a `hw::PciKey`: id, subsystem, revision; plus the BAR sizes); `Controller`: `identify` (`bochs_hw_init`: ID check, `VIDEO_MEMORY_64K` vs BAR0, QEMU extension discovery on revision ≥ 2, native byte order), `set_mode`, `set_format` (`XRGB8888`/`BGRX8888` through the byte-order register), `set_base`/`flip` (panning, page flip), `blank`, `disable`, `read_edid` (header check, base block and extensions within the 1 KiB window), `preferred_mode` (EDID, else `defx`x`defy`), `scanout_geometry` (a `fb::Geometry` over VRAM), `read_state` | `ctrl.rs` |

### Linux files covered

* `drivers/gpu/drm/tiny/bochs.c`: `bochs_uses_mmio`, `bochs_vga_writeb`,
  `bochs_vga_readb`, `bochs_dispi_read`, `bochs_dispi_write`,
  `bochs_hw_set_big_endian`, `bochs_hw_set_little_endian`,
  `bochs_get_edid_block`, `bochs_hw_read_edid`, `bochs_hw_init`,
  `bochs_hw_blank`, `bochs_hw_setmode`, `bochs_hw_setformat`,
  `bochs_hw_setbase`, `bochs_primary_plane_formats[]`,
  `bochs_primary_plane_helper_atomic_update` (the damage copy, via
  `fb::Surface::blit_damage`), `bochs_connector_helper_get_modes`,
  `bochs_mode_config_mode_valid`, `bochs_kms_init`'s limits, `defx`/`defy`,
  `bochs_pci_tbl[]`.
* `include/video/vga.h`: `VGA_ATT_W`, `VGA_MIS_W`, `VGA_IS1_RC`,
  `VGA_MIS_COLOR`.
* EDID decoding is `halos-fb`'s (`drm_edid.c`).

## Layout and ownership

```text
src/regs.rs       DISPI indices, BAR layout, the BOCHS_MMIO/BOCHS_PORTS hw::regs! maps
src/transport.rs  Transport, MmioTransport, PortTransport
src/mode.rs       mode_valid, Layout, pan (pure)
src/quirks.rs     bochs_pci_tbl, BochsType
src/ctrl.rs       Config, Controller, HwInfo, ByteOrder, DispiState
src/error.rs      hw::errors! vocabulary: Invalid, Unsupported (no Wait: nothing is waited on)
src/proofs.rs     Kani harnesses
tests/            scenario tests against halos-bochs-model through halos-sim
benches/          criterion: the per-frame register cost against ArrayMmio
```

One `Controller<X>` per display: it owns the register interface and what
`struct bochs_device` caches (identification results, programmed mode, scanout byte
order, stride). Register-writing methods take `&mut self`; `blank` takes
`&self` (it only touches the VGA attribute controller). VRAM (BAR0) is the
caller's mapping, described by `scanout_geometry()`; the driver never
touches it. No DMA, no interrupts, no fences. Nothing waits (every DISPI
write takes effect at once), so there is no `async fn`, no `Timeouts` and no
`Timeout` error.

Divergences from Linux, each documented at the method: `mode_valid` also
rejects widths that are not a multiple of 8 (QEMU silently rounds `XRES`
down); `set_format(BGRX8888)` is an error without the byte-order register
(Linux does nothing and the colours come out wrong); `set_base` refuses a
scanout that would leave VRAM or an address that is not on a pixel boundary
(QEMU would silently reset the offsets); `yres_virtual` saturates at the
16-bit register instead of truncating.

The model (`drivers/display/bochs/model`) is written from QEMU's `vga.c`
(`vbe_ioport_read/write_data`, `vbe_fixup_regs`), `vga-pci.c`,
`bochs-display.c` and `edid-generate.c`: the DISPI registers with QEMU's
fix-ups and clear-on-enable, VRAM and the scanout the registers select in
the selected byte order, the VGA attribute flip-flop and blanking, the
misc-output colour bit that moves `IS1`, EDID (base + CTA blocks), both
register interfaces, and faults (wrong `ID`, lying `VIDEO_MEMORY_64K`,
ignored writes, vanished device).

## Verification

| Component | Tier | How |
|-----------|------|-----|
| `mode` | T3 | Kani `layout_fits_{1024,1920,8192}` (any height, any VRAM up to 4 GiB: accepted modes fit, virtual height ≥ height), `pan_inverts_{4096,7680,32768}` (the registers address exactly the requested byte, `X_OFFSET` inside a line); unit test `every_width_at_its_memory_boundary` (every width × 8 VRAM sizes at the exact boundary); proptests over the model |
| `regs`, `transport` placement | T3 | Kani `register_windows` (every DISPI index and VGA port maps into its window, nothing else does); unit tests against `bochs-vbe.h` |
| `quirks` | T3 | Kani `pci_table` (exactly Linux's three rows bind); unit tests |
| Identify, mode set, format, base, blank, EDID | T2 | 15 bring-up scenarios: attach touches nothing, missing BAR0, PCI table via `ConfigBytes`, identify reads and the single byte-order write, revision 1 has no extensions, `bochs_hw_setmode`'s exact write order, invalid modes write nothing, EDID base + extension and preferred mode, no-EDID and unusable-EDID fall back to 1024x768, a test pattern drawn with `fb` is what the model scans out, `BGRX8888` through the byte-order register, page flip and panning, blanking on `VGA` and a no-op on `bochs-display`, the whole sequence over I/O ports, `disable` |
| Fault handling | T2 | 6 fault scenarios: vanished device (`Error::Gone`), wrong `ID`, VRAM smaller than BAR0 and the reverse, a wedged device visible in `read_state`, scanouts outside VRAM and unexpressible pans refused without writes |
| Audits (`tests/audit.rs`) | T2 | 5: `probe::audit::fences` and `sync` clean over bring-up, EDID, mode set, format, flip and blank on the MMIO BAR and the I/O ports (no DMA, so they guard future paths); surprise removal (`probe::Faulty` + a shared `Removal`, under `Sim::run_within`) at every access of that bring-up over the MMIO BAR (158 accesses), `bochs-display` (158) and the I/O ports (35): each run is `Gone`, or `Ok` with the clean result having lost only the `VGA_IS1_RC` read `bochs_hw_blank()` discards. The earlier `GoneAfter` sweep (now replaced) found `identify` accepting an all-ones `VIDEO_MEMORY_64K` or QEMU-extension `SIZE` read and `set_mode` reporting a mode set on an absent device; `identify` now checks both and `set_mode` reads `ENABLE` back once (not in Linux) |
| Driver vs model | T1 | 3 proptests: every valid mode programs what the device then shows (incl. QEMU's own virtual height); every in-VRAM pan lands on the byte computed; random rectangles drawn through `fb` are exactly the scanout |
| Whole stack | T2+ | `bochs_wasm_demo` under `wasmtime`; QEMU aarch64 `bochs-display` (MMIO, EDID 800x600, draw, read back, flip; screendump checksum match) and x86 `VGA` (I/O ports and MMIO agree; draw, XOR, read back, flip) |

Counts: 6 unit tests, 29 scenario/property/audit tests; `scripts/kani.sh -p
halos-bochs` runs 8 harnesses, the slowest 1.5 s. Kani with a symbolic
divisor (`fb_size / pitch`, `offset / stride`) runs far past the gate's
budget, so those harnesses fix the width or stride; the exhaustive unit
test and the model proptests cover the rest.

## Performance

`cargo bench -p halos-bochs` (criterion, `ArrayMmio` BAR + `NopHal`, x86_64,
release; measured before cohesion pass 4 and not re-run since). Drawing the frame is `halos-fb`'s bench.

| Benchmark | What it measures | Time |
|-----------|------------------|------|
| `flip` | `bochs_hw_setbase`: pan arithmetic, VRAM bound check, 3 DISPI stores | 5.1 ns |
| `set_mode` | `bochs_hw_setmode`: validation, layout, 10 DISPI stores | 4.2 ns |
| `blank` | `bochs_hw_blank`: 2 VGA stores, 1 load | 1.0 ns |

`benches/datapath.rs::probe_flip` is the `#[inline(never)]` entry for
`cargo asm`.

## Integrating

```text
cfg  = Config::for_pci(PciKey::read_from(&pci), bar0_len, bar2_len)?  // bochs_pci_tbl
dev  = Controller::new(MmioTransport::new(bar2), cfg)?    // or PortTransport::new(PortWindow::new(ports, 0)), bar2_len = 0
info = dev.identify(hal)?
(w, h) = dev.preferred_mode()
dev.set_mode(w, h)?; dev.set_format(DRM_FORMAT_XRGB8888)?; dev.blank(false)
fb   = fb::Surface::new(vram_mapping, dev.scanout_geometry()?)?
fb.blit_damage(&shadow, damage)?                          // the atomic_update damage copy
flip: draw page n at layout.page_offset(n), then dev.flip(n)?
```

QEMU's `VGA` leaves I/O decoding off after a bare-metal enumerator: set
`PCI_COMMAND_IO` before using `PortTransport` (the x86 scenario does).

## Known gaps

* No DRM object model: one plane, one CRTC, no atomic check/commit, no
  connector probing beyond the preferred mode (`drm_add_modes_noedid`'s
  list of fallback modes is not generated), no vblank timer, no
  `drm_panic` scanout hook (the caller has `scanout_geometry`).
* Only 32 bpp is programmed (as Linux); the model scans out only 32 bpp.
* `aperture_remove_conflicting_pci_devices` (evicting a firmware
  framebuffer driver) and runtime PM are the caller's.
* The `BOCHS_SIMICS`/`BOCHS_UNKNOWN` types are recorded but, as in Linux,
  change nothing.
* The QEMU EDID's CTA/DisplayID extensions are read but not decoded
  (`halos-fb` decodes the base block).
