# halos-venus

Shared Qualcomm picture sizes, plane placement and addressing. VIDC
codecs, display controllers and rotators can agree on one allocation
without depending on each other.

## Scope and Linux references

Formulas follow the Venus helpers in Linux Qualcomm
`techpack/video/include/uapi/vidc/media/msm_media_info.h` and
`include/media/msm_media_info.h` and the tiled calculations in
`techpack/display/rotator/sde_rotator_util.c`. The `Nv12Wide` layout
covers the 512-byte stride and 512-line luma alignment of the VIDC
default NV12 and NV21. `Nv12` selects the explicit 128-byte variant.

## Layout and ownership

`Grid::calculate` derives one field or frame in hardware plane order.
Tiled data and UBWC metadata occupy page-aligned planes. In memory,
each metadata plane comes before its data. `Surface::calculate` also
accounts for field-separated NV12 UBWC storage. `Surface::allocation`
reserves space for either organization. `used` reports the active size.
The caller owns the allocation. A mapping check validates a contiguous,
page-aligned segment in the 32-bit DMA aperture.

## Integrating

Choose a layout matching every participating IP. Reserve the allocation
before programming the devices. Pass the matching field's `addresses`
to the plane registers and use `pitch` for their byte strides. A codec
which accepts one base address gets the beginning of the allocation.
The client must enforce its own pixel formats, visibility, dimensional
limits, line stride fields and alignment restrictions.

## Verification

| Component | Tier | Evidence |
| --- | --- | --- |
| Plane sizes and pitch | T3 | Header examples, padding, odd dimensions, extrema, tiled and compressed storage |
| Field layout | T3 | Progressive reservation, interlaced allocation, field offsets and unsupported layouts |
| DMA addresses | T3 | Contiguous order, short mappings, final aperture page and wrap rejection |
| Invariants | T3 | Four Kani harnesses for the interlace envelope, TP10 packing, aperture and NV12 UBWC capacity |

Eight tests include three generated properties. In a separate comparison,
the Linux UAPI header and this library agreed on allocation, active bytes,
pitches and row counts for 82,668 combinations of 12 media formats and
83 widths by 83 heights, spanning 1 through 16,384. The Criterion target
compiles allocation and pitch calculations. No timings were measured.

## Known gaps

This is a memory layout library. It does not compress pixels, program
MMIO, map an IOMMU, manage fences or identify supported hardware. The
supported field-separated layout is NV12 UBWC within the Venus
interlace envelope. Device-specific crop and tile-origin rules belong
to the consuming drivers.
